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

import logging
import threading
import time
from functools import cached_property
from typing import TYPE_CHECKING

import numpy as np

from lerobot.cameras import make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected
from lerobot.utils.import_utils import _panda_py_available, require_package

from ..robot import Robot
from .config_franka_panda import NUM_JOINTS, FrankaPandaConfig, FrankaPandaRobotConfig

if TYPE_CHECKING or _panda_py_available:
    import panda_py
    from panda_py import controllers, libfranka
else:
    panda_py = None
    controllers = None
    libfranka = None

logger = logging.getLogger(__name__)

# End-effector twist expressed in the robot base frame, followed by the gripper
# opening in [0, 1] (1 = open).
TWIST_ACTION_KEYS = ("tcp.vx", "tcp.vy", "tcp.vz", "tcp.wx", "tcp.wy", "tcp.wz")
GRIPPER_KEY = "gripper.pos"
ACTION_KEYS = (*TWIST_ACTION_KEYS, GRIPPER_KEY)

JOINT_OBSERVATION_KEYS = tuple(f"joint_{i}.pos" for i in range(1, NUM_JOINTS + 1))
# TCP pose in the base frame: position in metres and the continuous 6D rotation
# representation (first two columns of the rotation matrix), i.e. the same
# layout as `rebot_rs_follower`.
TCP_OBSERVATION_KEYS = (
    "tcp.x",
    "tcp.y",
    "tcp.z",
    "tcp.r1",
    "tcp.r2",
    "tcp.r3",
    "tcp.r4",
    "tcp.r5",
    "tcp.r6",
)
STATE_OBSERVATION_KEYS = (*JOINT_OBSERVATION_KEYS, *TCP_OBSERVATION_KEYS, GRIPPER_KEY)


def limit_twist(twist: np.ndarray, max_linear: float, max_angular: float) -> np.ndarray:
    """Scale the linear and angular parts of a twist so neither exceeds its norm limit."""

    twist = np.asarray(twist, dtype=np.float64).copy()
    for part, limit in ((slice(0, 3), max_linear), (slice(3, 6), max_angular)):
        norm = float(np.linalg.norm(twist[part]))
        if norm > limit:
            twist[part] *= limit / norm
    return twist


def twist_to_joint_velocity(
    jacobian: np.ndarray, twist: np.ndarray, damping: float, max_joint_velocity: float
) -> np.ndarray:
    """Map a base-frame twist to joint velocities with a damped least-squares inverse.

    The result is scaled down as a whole (which keeps the Cartesian direction)
    when any joint would exceed ``max_joint_velocity``.
    """

    jacobian = np.asarray(jacobian, dtype=np.float64)
    if damping > 0.0:
        gram = jacobian @ jacobian.T + (damping**2) * np.eye(jacobian.shape[0])
        dq = jacobian.T @ np.linalg.solve(gram, twist)
    else:
        dq = np.linalg.pinv(jacobian) @ twist
    peak = float(np.max(np.abs(dq)))
    if peak > max_joint_velocity:
        dq = dq * (max_joint_velocity / peak)
    return dq


class _FrankaHand:
    """Runs the blocking Franka Hand commands and state read-out in one thread.

    ``grasp``/``move`` block for the whole motion, so they cannot be called from the
    control loop. This worker waits on a condition instead of spinning, executes
    only the most recent request, and is the only thread that talks to the gripper.
    """

    def __init__(self, gripper, config: FrankaPandaConfig):
        self._gripper = gripper
        self._config = config
        self._condition = threading.Condition()
        self._desired_open: bool | None = None
        self._stop_requested = False
        self._width: float | None = None
        self._max_width = float(config.gripper_max_width)
        self._read_warning_logged = False
        self._thread = threading.Thread(target=self._run, name="franka-hand", daemon=True)

    def start(self) -> None:
        self._refresh_state()
        self._thread.start()

    def request(self, open_gripper: bool) -> None:
        with self._condition:
            if self._desired_open != open_gripper:
                self._desired_open = open_gripper
                self._condition.notify()

    @property
    def normalized_position(self) -> float:
        """Opening in [0, 1]: the measured width, or the commanded state before any read-out."""

        with self._condition:
            width = self._width
            desired_open = self._desired_open
            max_width = self._max_width
        if width is None:
            return 0.0 if desired_open is False else 1.0
        return float(np.clip(width / max_width, 0.0, 1.0))

    def stop(self) -> None:
        with self._condition:
            self._stop_requested = True
            self._condition.notify()
        if self._thread.is_alive():
            self._thread.join(timeout=5.0)
            if self._thread.is_alive():
                logger.warning("Franka Hand worker did not stop within 5 seconds.")

    def _run(self) -> None:
        actual_open: bool | None = None
        while True:
            with self._condition:
                if not self._stop_requested and self._desired_open == actual_open:
                    self._condition.wait(self._config.gripper_poll_period_s)
                if self._stop_requested:
                    return
                target = self._desired_open

            if target is not None and target != actual_open:
                self._execute(target)
                # Also after a failed command: retrying the same command in a
                # loop would only repeat the failure. A new request retries it.
                actual_open = target
                self._refresh_state()
            elif self._config.gripper_poll_period_s is not None:
                self._refresh_state()

    def _execute(self, open_gripper: bool) -> None:
        cfg = self._config
        try:
            if open_gripper:
                ok = self._gripper.move(cfg.gripper_open_width, cfg.gripper_open_speed)
            else:
                ok = self._gripper.grasp(
                    cfg.gripper_grasp_width,
                    cfg.gripper_grasp_speed,
                    cfg.gripper_grasp_force,
                    cfg.gripper_epsilon_inner,
                    cfg.gripper_epsilon_outer,
                )
            if not ok:
                # `grasp` reports False when nothing is held within the epsilon
                # window, e.g. when closing on thin air.
                logger.debug("Franka Hand %s reported no success.", "open" if open_gripper else "grasp")
        except Exception as exc:
            logger.warning("Franka Hand %s failed: %s", "open" if open_gripper else "grasp", exc)

    def _refresh_state(self) -> None:
        try:
            state = self._gripper.read_once()
            width = float(state.width)
            max_width = float(getattr(state, "max_width", 0.0) or 0.0)
        except Exception as exc:
            if not self._read_warning_logged:
                logger.warning("Failed to read the Franka Hand state: %s", exc)
                self._read_warning_logged = True
            return
        self._read_warning_logged = False
        with self._condition:
            self._width = width
            if max_width > 0.0:
                self._max_width = max_width


class FrankaPanda(Robot):
    """Franka Emika Panda controlled with a Cartesian velocity through ``panda_py``.

    ``send_action`` only stores the newest end-effector twist. A background thread
    turns it into joint velocities at ``control_rate_hz`` using the current
    Jacobian and stops the arm when actions stop arriving.
    """

    config_class = FrankaPandaRobotConfig
    name = "franka_panda"

    def __init__(self, config: FrankaPandaRobotConfig):
        require_package("panda-python", extra="franka", import_name="panda_py")
        super().__init__(config)
        self.config = config
        self.cameras = make_cameras_from_configs(config.cameras)

        self._panda = None
        self._model = None
        self._controller = None
        self._hand: _FrankaHand | None = None
        self._connected = False

        # Serialises everything that drives the arm: the control step, blocking
        # point-to-point moves and controller restarts.
        self._arm_lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._twist_command = np.zeros(6, dtype=np.float64)
        self._twist_stamp = 0.0
        self._watchdog_tripped = False

        self._stop_event = threading.Event()
        self._control_thread: threading.Thread | None = None
        self._fault: Exception | None = None
        self._fault_count = 0

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        features: dict[str, type | tuple] = dict.fromkeys(STATE_OBSERVATION_KEYS, float)
        for cam_name, cfg in self.config.cameras.items():
            if getattr(cfg, "use_rgb", True):
                features[cam_name] = (cfg.height, cfg.width, 3)
            if getattr(cfg, "use_depth", False):
                features[f"{cam_name}_depth"] = (cfg.height, cfg.width, 1)
        return features

    @cached_property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys(ACTION_KEYS, float)

    @property
    def is_connected(self) -> bool:
        return (
            self._connected
            and self._panda is not None
            and all(cam.is_connected for cam in self.cameras.values())
        )

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        try:
            self._connect()
        except BaseException:
            # The controller may already be running when a later step (gripper,
            # camera) fails. Never leave it active behind a failed connect().
            self.disconnect()
            raise

    def _connect(self) -> None:
        cfg = self.config
        self._panda = panda_py.Panda(cfg.hostname)
        self._model = self._panda.get_model()
        self._controller = controllers.IntegratedVelocity(
            stiffness=np.asarray(cfg.stiffness, dtype=np.float64),
            damping=np.asarray(cfg.damping, dtype=np.float64),
        )

        if cfg.move_to_start_on_connect and not self._move_to_start():
            logger.warning("Franka Panda did not reach the start position during connect().")
        self._panda.start_controller(self._controller)

        if cfg.use_gripper:
            gripper = libfranka.Gripper(cfg.gripper_hostname or cfg.hostname)
            self._hand = _FrankaHand(gripper, cfg)
            self._hand.start()
            if cfg.open_gripper_on_connect:
                self._hand.request(open_gripper=True)

        for camera in self.cameras.values():
            camera.connect()

        with self._command_lock:
            self._twist_command.fill(0.0)
            self._twist_stamp = 0.0
        self._fault = None
        self._stop_event.clear()
        self._control_thread = threading.Thread(
            target=self._control_loop, name="franka-panda-control", daemon=True
        )
        self._control_thread.start()
        self._connected = True
        logger.info("%s connected to %s.", self, cfg.hostname)

    def _move_to_start(self) -> bool:
        """Blocking move to the configured start joint configuration."""

        cfg = self.config
        if cfg.start_position is None:
            return bool(self._panda.move_to_start(speed_factor=cfg.start_speed_factor))
        return bool(
            self._panda.move_to_joint_position(
                np.asarray(cfg.start_position, dtype=np.float64),
                speed_factor=cfg.start_speed_factor,
            )
        )

    def reset_to_initial_position(self) -> bool:
        """Move back to the start position and resume velocity control.

        The control thread is held off for the whole move, so it cannot command
        the velocity controller while panda_py runs its own motion.
        """

        if self._panda is None:
            return False
        with self._command_lock:
            self._twist_command.fill(0.0)
            self._twist_stamp = 0.0
        reached = False
        with self._arm_lock:
            try:
                reached = self._move_to_start()
            except Exception as exc:
                logger.warning("Franka Panda move to the start position failed: %s", exc)
            # `move_to_*` replaces the running controller; velocity control has
            # to be started again afterwards, also when the move failed.
            self._panda.start_controller(self._controller)
        if not reached:
            logger.warning("Franka Panda did not reach the start position.")
        return reached

    def _current_twist(self) -> np.ndarray:
        """Latest commanded twist, or zero when it is older than the watchdog timeout."""

        with self._command_lock:
            twist = self._twist_command.copy()
            age = time.monotonic() - self._twist_stamp
        if age <= self.config.action_timeout_s:
            self._watchdog_tripped = False
            return twist
        if np.any(twist) and not self._watchdog_tripped:
            logger.warning(
                "No Franka Panda action for %.2f s (limit %.2f s); stopping the arm.",
                age,
                self.config.action_timeout_s,
            )
            self._watchdog_tripped = True
        return np.zeros(6, dtype=np.float64)

    def _control_step(self) -> None:
        # Surfaces an error stored by panda_py's real-time thread (e.g. a reflex).
        self._panda.raise_error()
        twist = self._current_twist()
        if np.any(twist):
            state = self._panda.get_state()
            # libfranka returns the 6x7 Jacobian as a column-major array.
            jacobian = np.asarray(
                self._model.zero_jacobian(libfranka.Frame.kEndEffector, state), dtype=np.float64
            ).reshape(6, NUM_JOINTS, order="F")
            dq = twist_to_joint_velocity(
                jacobian, twist, self.config.jacobian_damping, self.config.max_joint_velocity
            )
        else:
            dq = np.zeros(NUM_JOINTS, dtype=np.float64)
        self._controller.set_control(dq)

    def _control_loop(self) -> None:
        period = 1.0 / self.config.control_rate_hz
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                with self._arm_lock:
                    if self._stop_event.is_set():
                        return
                    self._control_step()
            except Exception as exc:
                if not self._recover_from_fault(exc):
                    return
                next_tick = time.monotonic()
                continue

            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                # Running late: do not try to catch up with a burst of steps.
                next_tick = time.monotonic()

    def _recover_from_fault(self, exc: Exception) -> bool:
        """Handle a control-step failure. Returns False when the loop must stop."""

        self._fault_count += 1
        # Never resume with a command that predates the fault.
        with self._command_lock:
            self._twist_command.fill(0.0)
            self._twist_stamp = 0.0

        if not self.config.auto_recover:
            logger.error("Franka Panda control stopped after an error: %s", exc)
            self._fault = exc
            return False

        logger.warning("Franka Panda control error: %s. Attempting recovery.", exc)
        while not self._stop_event.wait(1.0):
            try:
                with self._arm_lock:
                    if self._stop_event.is_set():
                        return False
                    # `start_controller` runs libfranka's automatic error recovery.
                    self._panda.start_controller(self._controller)
                logger.info("Franka Panda controller restarted.")
                return True
            except Exception as retry_exc:
                logger.warning("Franka Panda recovery failed: %s. Retrying.", retry_exc)
        return False

    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        state = self._panda.get_state()
        q = np.asarray(state.q, dtype=np.float64)
        # O_T_EE is a column-major 4x4 homogeneous transform.
        pose = np.asarray(state.O_T_EE, dtype=np.float64).reshape(4, 4, order="F")
        rotation_6d = pose[:3, :2].T.reshape(6)

        obs: RobotObservation = {key: float(q[i]) for i, key in enumerate(JOINT_OBSERVATION_KEYS)}
        obs["tcp.x"] = float(pose[0, 3])
        obs["tcp.y"] = float(pose[1, 3])
        obs["tcp.z"] = float(pose[2, 3])
        obs.update({f"tcp.r{i + 1}": float(value) for i, value in enumerate(rotation_6d)})
        obs[GRIPPER_KEY] = self._hand.normalized_position if self._hand is not None else 1.0

        for cam_key, cam in self.cameras.items():
            cam_cfg = self.config.cameras[cam_key]
            if getattr(cam_cfg, "use_rgb", True):
                obs[cam_key] = cam.read_latest()
            if getattr(cam_cfg, "use_depth", False):
                obs[f"{cam_key}_depth"] = cam.read_latest_depth()
        return obs

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        if self._fault is not None:
            raise RuntimeError("Franka Panda control loop stopped after an error.") from self._fault

        missing = [key for key in ACTION_KEYS if key not in action]
        if missing:
            raise ValueError(f"Missing franka_panda action keys: {missing}")

        twist = np.array([float(action[key]) for key in TWIST_ACTION_KEYS], dtype=np.float64)
        if not np.all(np.isfinite(twist)):
            raise ValueError(f"franka_panda received a non-finite twist: {twist}")
        twist = limit_twist(twist, self.config.max_linear_velocity, self.config.max_angular_velocity)
        open_gripper = float(action[GRIPPER_KEY]) >= self.config.gripper_threshold

        with self._command_lock:
            self._twist_command = twist
            self._twist_stamp = time.monotonic()
        if self._hand is not None:
            self._hand.request(open_gripper)

        sent: RobotAction = {key: float(twist[i]) for i, key in enumerate(TWIST_ACTION_KEYS)}
        # The hand executes a binary command, so that is what was actually sent.
        sent[GRIPPER_KEY] = 1.0 if open_gripper else 0.0
        return sent

    def disconnect(self) -> None:
        """Stop the arm and release the hardware.

        Idempotent and safe after a partially failed ``connect()``, hence not
        guarded by ``check_if_not_connected``.
        """

        self._connected = False
        self._stop_event.set()
        thread = self._control_thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=5.0)
            if thread.is_alive():
                logger.warning("Franka Panda control thread did not stop within 5 seconds.")
        self._control_thread = None

        panda = self._panda
        if panda is not None:
            with self._arm_lock:
                try:
                    if self._controller is not None:
                        self._controller.set_control(np.zeros(NUM_JOINTS, dtype=np.float64))
                    panda.stop_controller()
                except Exception as exc:
                    logger.warning("Failed to stop the Franka Panda controller: %s", exc)

        if self._hand is not None:
            self._hand.stop()
            self._hand = None

        for camera in self.cameras.values():
            try:
                if camera.is_connected:
                    camera.disconnect()
            except Exception as exc:
                logger.warning("Failed to disconnect a Franka Panda camera: %s", exc)

        self._panda = None
        self._model = None
        self._controller = None
        if panda is not None:
            logger.info("%s disconnected.", self)
