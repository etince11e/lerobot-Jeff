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

import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from lerobot.teleoperators.spacemouse import SpaceMouseTeleop, SpaceMouseTeleopConfig
from lerobot.teleoperators.spacemouse.teleop_spacemouse import ACTION_KEYS, apply_deadzone

_MODULE = "lerobot.teleoperators.spacemouse.teleop_spacemouse"
_NUM_BUTTONS = 15


class FakeDevice:
    """Stands in for the SpaceMouse: returns whatever state the test last set."""

    def __init__(self, num_buttons: int = _NUM_BUTTONS):
        self._lock = threading.Lock()
        self._state = self.make_state(num_buttons=num_buttons)
        self.num_buttons = num_buttons
        self.reads = 0
        self.closed = False
        self.error: Exception | None = None

    def make_state(self, num_buttons: int | None = None, pressed: tuple[int, ...] = (), **axes):
        num_buttons = self.num_buttons if num_buttons is None else num_buttons
        buttons = [1 if i in pressed else 0 for i in range(num_buttons)]
        values = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0, **axes}
        return SimpleNamespace(t=0.0, buttons=buttons, **values)

    def set(self, pressed: tuple[int, ...] = (), **axes) -> None:
        with self._lock:
            self._state = self.make_state(pressed=pressed, **axes)

    def read(self):
        with self._lock:
            self.reads += 1
            if self.error is not None:
                raise self.error
            return self._state

    def close(self):
        self.closed = True

    def wait_for_reads(self, count: int = 3) -> None:
        with self._lock:
            target = self.reads + count
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            with self._lock:
                if self.reads >= target:
                    return
            time.sleep(0.002)
        raise AssertionError("SpaceMouse reader thread is not polling")


@pytest.fixture
def device():
    return FakeDevice()


def _api_v2(device: FakeDevice) -> SimpleNamespace:
    api = SimpleNamespace(open_kwargs=None)

    def open(callback=None, device=None, device_index=0):  # noqa: A001
        api.open_kwargs = {"device": device, "device_index": device_index}
        return api.device

    api.device = device
    api.open = open
    return api


def _api_v1(device: FakeDevice) -> SimpleNamespace:
    api = SimpleNamespace(open_kwargs=None)

    def open(callback=None, device=None, DeviceNumber=0):  # noqa: A001, N803
        api.open_kwargs = {"device": device, "DeviceNumber": DeviceNumber}
        return True

    api.open = open
    api.read = device.read
    api.close = device.close
    return api


def _make_teleop(**overrides) -> SpaceMouseTeleop:
    with patch(f"{_MODULE}.require_package", lambda *a, **kw: None):
        return SpaceMouseTeleop(SpaceMouseTeleopConfig(deadzone=0.0, **overrides))


@pytest.fixture
def teleop(device):
    teleop = _make_teleop()
    with patch(f"{_MODULE}.pyspacemouse", _api_v2(device)):
        teleop.connect()
        yield teleop
        teleop.disconnect()


def test_apply_deadzone_is_continuous():
    assert apply_deadzone(0.01, 0.02) == 0.0
    assert apply_deadzone(-0.02, 0.02) == 0.0
    assert apply_deadzone(1.0, 0.02) == pytest.approx(1.0)
    assert apply_deadzone(-0.51, 0.02) == pytest.approx(-0.5)
    assert apply_deadzone(0.3, 0.0) == pytest.approx(0.3)


def test_config_validation():
    with pytest.raises(ValueError, match="Unknown SpaceMouse axis"):
        SpaceMouseTeleopConfig(translation_axes=["y", "-x", "w"])
    with pytest.raises(ValueError, match="distinct"):
        SpaceMouseTeleopConfig(grasp_button=1, release_button=1)
    with pytest.raises(ValueError, match="deadzone"):
        SpaceMouseTeleopConfig(deadzone=1.0)


def test_idle_device_gives_zero_twist_and_open_gripper(teleop, device):
    device.wait_for_reads()

    action = teleop.get_action()

    assert tuple(action) == ACTION_KEYS == tuple(teleop.action_features)
    assert all(action[key] == 0.0 for key in ACTION_KEYS[:6])
    assert action["gripper.pos"] == 1.0
    assert not teleop.get_reset_button()


def test_axis_mapping_and_scaling(teleop, device):
    device.set(x=0.5, y=1.0, z=-0.2, roll=0.4, pitch=-1.0, yaw=0.6)
    device.wait_for_reads()

    action = teleop.get_action()

    # Translation at 0.10 m/s full scale: robot x <- y, y <- -x, z <- z.
    assert action["tcp.vx"] == pytest.approx(0.10)
    assert action["tcp.vy"] == pytest.approx(-0.05)
    assert action["tcp.vz"] == pytest.approx(-0.02)
    # Rotation at 0.3 / 0.3 / 0.5 rad/s full scale: wx <- roll, wy <- pitch, wz <- -yaw.
    assert action["tcp.wx"] == pytest.approx(0.12)
    assert action["tcp.wy"] == pytest.approx(-0.3)
    assert action["tcp.wz"] == pytest.approx(-0.3)


def test_rotation_can_be_disabled(device):
    teleop = _make_teleop(enable_rotation=False)
    with patch(f"{_MODULE}.pyspacemouse", _api_v2(device)):
        teleop.connect()
        try:
            device.set(x=1.0, roll=1.0, pitch=1.0, yaw=1.0)
            device.wait_for_reads()
            action = teleop.get_action()
        finally:
            teleop.disconnect()

    assert action["tcp.vy"] == pytest.approx(-0.10)
    assert (action["tcp.wx"], action["tcp.wy"], action["tcp.wz"]) == (0.0, 0.0, 0.0)


def test_gripper_buttons_latch(teleop, device):
    device.set(pressed=(7,))
    device.wait_for_reads()
    assert teleop.get_action()["gripper.pos"] == 0.0

    # Releasing the grasp button keeps the gripper closed.
    device.set()
    device.wait_for_reads()
    assert teleop.get_action()["gripper.pos"] == 0.0

    device.set(pressed=(8,))
    device.wait_for_reads()
    assert teleop.get_action()["gripper.pos"] == 1.0


def test_home_button_reports_each_press_once(teleop, device):
    device.set(pressed=(5,))
    device.wait_for_reads()

    assert teleop.get_reset_button()
    # Still held: no second request.
    device.wait_for_reads()
    assert not teleop.get_reset_button()

    device.set()
    device.wait_for_reads()
    device.set(pressed=(5,))
    device.wait_for_reads()
    assert teleop.get_reset_button()


def test_button_held_at_connect_is_not_a_press(device):
    device.set(pressed=(5, 7))
    teleop = _make_teleop()
    with patch(f"{_MODULE}.pyspacemouse", _api_v2(device)):
        teleop.connect()
        try:
            device.wait_for_reads()
            assert teleop.get_action()["gripper.pos"] == 1.0
            assert not teleop.get_reset_button()
        finally:
            teleop.disconnect()


def test_button_index_beyond_device_fails_at_connect():
    device = FakeDevice(num_buttons=2)
    teleop = _make_teleop()

    with (
        patch(f"{_MODULE}.pyspacemouse", _api_v2(device)),
        pytest.raises(ValueError, match="reports 2 buttons"),
    ):
        teleop.connect()

    assert device.closed
    assert not teleop.is_connected


def test_two_button_device_with_matching_config():
    device = FakeDevice(num_buttons=2)
    teleop = _make_teleop(grasp_button=0, release_button=1, home_button=None)
    with patch(f"{_MODULE}.pyspacemouse", _api_v2(device)):
        teleop.connect()
        try:
            device.set(pressed=(0,))
            device.wait_for_reads()
            assert teleop.get_action()["gripper.pos"] == 0.0
            assert not teleop.get_reset_button()
        finally:
            teleop.disconnect()


def test_device_selection_with_both_api_generations(device):
    api_v2 = _api_v2(device)
    teleop = _make_teleop(device="SpaceMouse Pro", device_index=1)
    with patch(f"{_MODULE}.pyspacemouse", api_v2):
        teleop.connect()
        teleop.disconnect()
    assert api_v2.open_kwargs == {"device": "SpaceMouse Pro", "device_index": 1}
    assert device.closed

    device = FakeDevice()
    api_v1 = _api_v1(device)
    teleop = _make_teleop(device_index=1)
    with patch(f"{_MODULE}.pyspacemouse", api_v1):
        teleop.connect()
        try:
            device.set(y=1.0)
            device.wait_for_reads()
            assert teleop.get_action()["tcp.vx"] == pytest.approx(0.10)
        finally:
            teleop.disconnect()
    assert api_v1.open_kwargs == {"device": None, "DeviceNumber": 1}
    assert device.closed


def test_open_failure_is_reported(device):
    api = _api_v1(device)
    api.open = lambda: False
    teleop = _make_teleop()

    with patch(f"{_MODULE}.pyspacemouse", api), pytest.raises(RuntimeError, match="Failed to open"):
        teleop.connect()

    assert not teleop.is_connected


def test_read_failure_surfaces_in_get_action(teleop, device):
    device.set(y=1.0)
    device.wait_for_reads()
    device.error = OSError("device unplugged")

    deadline = time.monotonic() + 2.0
    while teleop._reader_error is None and time.monotonic() < deadline:
        time.sleep(0.005)

    with pytest.raises(RuntimeError, match="stopped responding"):
        teleop.get_action()


def test_stale_readings_command_zero_velocity(device):
    teleop = _make_teleop(stale_timeout_s=0.05)
    with patch(f"{_MODULE}.pyspacemouse", _api_v2(device)):
        teleop.connect()
        try:
            device.set(y=1.0)
            device.wait_for_reads()
            assert teleop.get_action()["tcp.vx"] == pytest.approx(0.10)

            # Reader stuck inside a read while the deflection is cached.
            release = threading.Event()
            original_read = device.read

            def blocked_read():
                release.wait(2.0)
                return original_read()

            teleop._read = blocked_read
            teleop._stop_event.set()
            teleop._thread.join(timeout=2.0)
            teleop._stop_event.clear()
            teleop._thread = threading.Thread(target=teleop._reader_loop, daemon=True)
            teleop._thread.start()
            time.sleep(0.15)

            assert teleop.get_action()["tcp.vx"] == 0.0
            release.set()
        finally:
            teleop.disconnect()
