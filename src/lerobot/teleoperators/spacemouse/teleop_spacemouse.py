#!/usr/bin/env python

# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import inspect
import logging
import threading
import time
from collections.abc import Callable
from functools import cached_property
from typing import TYPE_CHECKING, Any

import numpy as np

from lerobot.lerobot_types import RobotAction
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected
from lerobot.utils.import_utils import _pyspacemouse_available, require_package

from ..teleoperator import Teleoperator
from .config_spacemouse import SPACEMOUSE_AXES, SpaceMouseTeleopConfig, parse_axis

if TYPE_CHECKING or _pyspacemouse_available:
    import pyspacemouse
else:
    pyspacemouse = None

logger = logging.getLogger(__name__)

TWIST_ACTION_KEYS = ("tcp.vx", "tcp.vy", "tcp.vz", "tcp.wx", "tcp.wy", "tcp.wz")
GRIPPER_KEY = "gripper.pos"
ACTION_KEYS = (*TWIST_ACTION_KEYS, GRIPPER_KEY)

# How long connect() waits for a first HID report to validate the button indices.
_FIRST_STATE_TIMEOUT_S = 1.0


def apply_deadzone(value: float, deadzone: float) -> float:
    """Zero small deflections and rescale the rest so the output stays continuous."""

    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    return float(np.sign(value) * (magnitude - deadzone) / (1.0 - deadzone))


class SpaceMouseTeleop(Teleoperator):
    """3Dconnexion SpaceMouse teleoperator producing an end-effector twist.

    A background thread drains the HID reports, so ``get_action`` never blocks
    and always returns the newest deflection. Two buttons latch the gripper
    command, a third one requests a move to the home position.
    """

    config_class = SpaceMouseTeleopConfig
    name = "spacemouse"

    def __init__(self, config: SpaceMouseTeleopConfig):
        require_package("pyspacemouse", extra="spacemouse")
        super().__init__(config)
        self.config = config

        self._axis_map = [parse_axis(spec) for spec in (*config.translation_axes, *config.rotation_axes)]
        self._scales = np.array(
            [config.translation_scale] * 3
            + (list(config.rotation_scale) if config.enable_rotation else [0.0] * 3),
            dtype=np.float64,
        )

        self._read: Callable[[], Any] | None = None
        self._close: Callable[[], Any] | None = None
        self._lock = threading.Lock()
        self._axes = dict.fromkeys(SPACEMOUSE_AXES, 0.0)
        self._last_read_time = 0.0
        self._previous_buttons: list[int] = []
        self._gripper_open = True
        self._home_requested = False
        self._reader_error: Exception | None = None
        self._stale_warning_logged = False
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    @cached_property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys(ACTION_KEYS, float)

    @cached_property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._read is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def _open_device(self) -> None:
        """Open the device with either pyspacemouse API generation.

        pyspacemouse 2.x returns a device object with ``read()``/``close()`` and
        selects among identical devices with ``device_index``; 1.x uses
        ``DeviceNumber`` and module-level ``read()``/``close()``.
        """

        kwargs: dict[str, Any] = {}
        if self.config.device is not None:
            kwargs["device"] = self.config.device
        parameters = inspect.signature(pyspacemouse.open).parameters
        if "device_index" in parameters:
            kwargs["device_index"] = self.config.device_index
        elif "DeviceNumber" in parameters:
            kwargs["DeviceNumber"] = self.config.device_index

        device = pyspacemouse.open(**kwargs)
        if not device:
            raise RuntimeError(
                "Failed to open the SpaceMouse. Check that it is plugged in and that the udev "
                "rule granting access to its hidraw device is installed."
            )
        if hasattr(device, "read"):
            self._read = device.read
            self._close = getattr(device, "close", None)
        else:
            self._read = pyspacemouse.read
            self._close = getattr(pyspacemouse, "close", None)

    def _validate_buttons(self, buttons: list[int]) -> None:
        configured = {
            "grasp_button": self.config.grasp_button,
            "release_button": self.config.release_button,
            "home_button": self.config.home_button,
        }
        invalid = {name: idx for name, idx in configured.items() if idx is not None and idx >= len(buttons)}
        if invalid:
            raise ValueError(
                f"This SpaceMouse reports {len(buttons)} buttons, but the config uses {invalid}. "
                "Set e.g. --teleop.grasp_button=0 --teleop.release_button=1 --teleop.home_button=null."
            )

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self._open_device()
        try:
            # Wait briefly for a first report so wrong button indices fail here
            # rather than as a silently dead button during teleoperation.
            deadline = time.monotonic() + _FIRST_STATE_TIMEOUT_S
            state = None
            while state is None and time.monotonic() < deadline:
                state = self._read()
                if state is None:
                    time.sleep(self.config.poll_period_s)
            if state is None:
                logger.warning("No SpaceMouse report received yet; button indices are not validated.")
            else:
                buttons = list(state.buttons)
                self._validate_buttons(buttons)
                # Treat buttons already held at start-up as "not newly pressed".
                self._previous_buttons = buttons
        except BaseException:
            self.disconnect()
            raise

        self._gripper_open = True
        self._home_requested = False
        self._reader_error = None
        self._last_read_time = time.monotonic()
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._reader_loop, name="spacemouse-reader", daemon=True)
        self._thread.start()
        logger.info("%s connected.", self)

    def _handle_state(self, state: Any) -> None:
        buttons = list(state.buttons)
        previous = self._previous_buttons

        def pressed(index: int | None) -> bool:
            if index is None or index >= len(buttons):
                return False
            was_down = bool(previous[index]) if index < len(previous) else False
            return bool(buttons[index]) and not was_down

        with self._lock:
            for axis in SPACEMOUSE_AXES:
                self._axes[axis] = float(getattr(state, axis))
            if pressed(self.config.grasp_button):
                self._gripper_open = False
            if pressed(self.config.release_button):
                self._gripper_open = True
            if pressed(self.config.home_button):
                self._home_requested = True
        self._previous_buttons = buttons

    def _reader_loop(self) -> None:
        read = self._read
        while not self._stop_event.is_set():
            try:
                state = read()
                if state is not None:
                    self._handle_state(state)
                with self._lock:
                    self._last_read_time = time.monotonic()
            except Exception as exc:
                if not self._stop_event.is_set():
                    logger.error("SpaceMouse read failed: %s", exc)
                    with self._lock:
                        self._reader_error = exc
                return
            self._stop_event.wait(self.config.poll_period_s)

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        with self._lock:
            error = self._reader_error
            axes = dict(self._axes)
            age = time.monotonic() - self._last_read_time
            gripper_open = self._gripper_open
        if error is not None:
            raise RuntimeError("The SpaceMouse stopped responding.") from error

        if age > self.config.stale_timeout_s:
            # The reader is stuck inside a read: the cached deflection is no
            # longer what the operator is doing.
            if not self._stale_warning_logged:
                logger.warning("SpaceMouse readings are stale (%.2f s); commanding zero velocity.", age)
                self._stale_warning_logged = True
            twist = np.zeros(6, dtype=np.float64)
        else:
            self._stale_warning_logged = False
            raw = np.array(
                [sign * apply_deadzone(axes[axis], self.config.deadzone) for axis, sign in self._axis_map],
                dtype=np.float64,
            )
            twist = raw * self._scales

        action: RobotAction = {key: float(twist[i]) for i, key in enumerate(TWIST_ACTION_KEYS)}
        action[GRIPPER_KEY] = 1.0 if gripper_open else 0.0
        return action

    def get_reset_button(self) -> bool:
        """Return True once for every press of the home button."""

        with self._lock:
            requested = self._home_requested
            self._home_requested = False
        return requested

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        pass

    def disconnect(self) -> None:
        """Stop the reader and close the device. Idempotent."""

        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        self._thread = None

        close = self._close
        was_open = self._read is not None
        self._read = None
        self._close = None
        if close is not None:
            try:
                close()
            except Exception as exc:
                logger.warning("Failed to close the SpaceMouse: %s", exc)
        if was_open:
            logger.info("%s disconnected.", self)
