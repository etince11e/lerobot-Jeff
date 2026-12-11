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

import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from lerobot.robots.franka_panda import FrankaPanda, FrankaPandaRobotConfig
from lerobot.robots.franka_panda.franka_panda import (
    ACTION_KEYS,
    STATE_OBSERVATION_KEYS,
    limit_twist,
    twist_to_joint_velocity,
)

_MODULE = "lerobot.robots.franka_panda.franka_panda"

# A fixed, well-conditioned 6x7 Jacobian.
_JACOBIAN = np.random.default_rng(0).normal(size=(6, 7))
_POSE = np.array(
    [
        [0.0, -1.0, 0.0, 0.3],
        [1.0, 0.0, 0.0, -0.1],
        [0.0, 0.0, 1.0, 0.5],
        [0.0, 0.0, 0.0, 1.0],
    ]
)


class FakeController:
    def __init__(self, stiffness, damping):
        self.stiffness = stiffness
        self.damping = damping
        self.commands: list[np.ndarray] = []

    def set_control(self, dq):
        self.commands.append(np.asarray(dq, dtype=np.float64).copy())


class FakeModel:
    def zero_jacobian(self, frame, state):
        assert frame == "kEndEffector"
        return _JACOBIAN.flatten(order="F").tolist()


class FakePanda:
    def __init__(self, hostname):
        self.hostname = hostname
        self.events: list[str] = []
        self.errors: list[Exception] = []
        self.move_duration_s = 0.0
        self.controller: FakeController | None = None
        self.commands_during_move = 0

    def get_model(self):
        return FakeModel()

    def _move(self, name):
        before = len(self.controller.commands) if self.controller else 0
        time.sleep(self.move_duration_s)
        after = len(self.controller.commands) if self.controller else 0
        self.commands_during_move += after - before
        self.events.append(name)
        return True

    def move_to_start(self, speed_factor=0.2):
        return self._move("move_to_start")

    def move_to_joint_position(self, positions, speed_factor=0.2):
        self.last_joint_target = np.asarray(positions)
        return self._move("move_to_joint_position")

    def start_controller(self, controller):
        self.controller = controller
        self.events.append("start_controller")

    def stop_controller(self):
        self.events.append("stop_controller")

    def raise_error(self):
        if self.errors:
            raise self.errors.pop(0)

    def get_state(self):
        return SimpleNamespace(
            q=[0.1 * i for i in range(1, 8)],
            O_T_EE=_POSE.flatten(order="F").tolist(),
        )


class FakeGripper:
    def __init__(self, hostname):
        self.hostname = hostname
        self.calls: list[tuple] = []
        self.width = 0.08

    def move(self, width, speed):
        self.calls.append(("move", width, speed))
        self.width = width
        return True

    def grasp(self, width, speed, force, epsilon_inner, epsilon_outer):
        self.calls.append(("grasp", width, speed, force, epsilon_inner, epsilon_outer))
        self.width = 0.02
        return True

    def read_once(self):
        return SimpleNamespace(width=self.width, max_width=0.08, is_grasped=False)


@pytest.fixture
def fakes():
    created = SimpleNamespace(pandas=[], grippers=[])

    def make_panda(hostname):
        created.pandas.append(FakePanda(hostname))
        return created.pandas[-1]

    def make_gripper(hostname):
        created.grippers.append(FakeGripper(hostname))
        return created.grippers[-1]

    with (
        patch(f"{_MODULE}.require_package", lambda *a, **kw: None),
        patch(f"{_MODULE}.panda_py", SimpleNamespace(Panda=make_panda)),
        patch(f"{_MODULE}.controllers", SimpleNamespace(IntegratedVelocity=FakeController)),
        patch(
            f"{_MODULE}.libfranka",
            SimpleNamespace(Gripper=make_gripper, Frame=SimpleNamespace(kEndEffector="kEndEffector")),
        ),
    ):
        yield created


def _make_robot(**overrides) -> FrankaPanda:
    cfg = FrankaPandaRobotConfig(hostname="172.16.0.2", gripper_poll_period_s=0.01, **overrides)
    return FrankaPanda(cfg)


def _action(**overrides) -> dict[str, float]:
    action = dict.fromkeys(ACTION_KEYS, 0.0)
    action["gripper.pos"] = 1.0
    action.update(overrides)
    return action


def _wait_for(predicate, timeout_s: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


def test_limit_twist_scales_each_part_by_its_norm():
    twist = limit_twist(np.array([3.0, 4.0, 0.0, 0.0, 0.0, 0.1]), max_linear=0.5, max_angular=1.0)

    np.testing.assert_allclose(twist[:3], [0.3, 0.4, 0.0])
    np.testing.assert_allclose(twist[3:], [0.0, 0.0, 0.1])


def test_twist_to_joint_velocity_realises_the_twist():
    twist = np.array([0.05, -0.02, 0.01, 0.1, 0.0, -0.2])

    for damping in (0.0, 1e-4):
        dq = twist_to_joint_velocity(_JACOBIAN, twist, damping, max_joint_velocity=100.0)
        np.testing.assert_allclose(_JACOBIAN @ dq, twist, atol=1e-6)


def test_twist_to_joint_velocity_scales_down_keeping_direction():
    twist = np.array([5.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    unlimited = twist_to_joint_velocity(_JACOBIAN, twist, 0.0, max_joint_velocity=1e9)

    dq = twist_to_joint_velocity(_JACOBIAN, twist, 0.0, max_joint_velocity=0.5)

    assert np.max(np.abs(dq)) == pytest.approx(0.5)
    np.testing.assert_allclose(dq / np.linalg.norm(dq), unlimited / np.linalg.norm(unlimited))


def test_config_validation():
    with pytest.raises(ValueError, match="stiffness"):
        FrankaPandaRobotConfig(hostname="h", stiffness=[1.0, 2.0])
    with pytest.raises(ValueError, match="start_position"):
        FrankaPandaRobotConfig(hostname="h", start_position=[0.0] * 6)
    with pytest.raises(ValueError, match="action_timeout_s"):
        FrankaPandaRobotConfig(hostname="h", action_timeout_s=0.0)


def test_features(fakes):
    robot = _make_robot()

    assert tuple(robot.action_features) == ACTION_KEYS
    assert tuple(robot.observation_features) == STATE_OBSERVATION_KEYS
    assert not robot.is_connected


def test_connect_moves_to_start_before_starting_velocity_control(fakes):
    robot = _make_robot()
    robot.connect()
    try:
        panda = fakes.pandas[0]
        assert panda.hostname == "172.16.0.2"
        assert panda.events[:2] == ["move_to_start", "start_controller"]
        assert fakes.grippers[0].hostname == "172.16.0.2"
        assert robot.is_connected
        # The hand is opened once at start-up.
        assert _wait_for(lambda: ("move", 0.08, 0.12) in fakes.grippers[0].calls)
    finally:
        robot.disconnect()

    assert "stop_controller" in panda.events
    assert not robot.is_connected
    robot.disconnect()  # idempotent


def test_custom_start_position_is_used(fakes):
    start = [0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.7]
    robot = _make_robot(start_position=start, use_gripper=False)
    robot.connect()
    try:
        panda = fakes.pandas[0]
        assert panda.events[0] == "move_to_joint_position"
        np.testing.assert_allclose(panda.last_joint_target, start)
        assert not fakes.grippers
    finally:
        robot.disconnect()


def test_observation_layout(fakes):
    robot = _make_robot()
    robot.connect()
    try:
        assert _wait_for(lambda: fakes.grippers[0].calls)
        obs = robot.get_observation()
    finally:
        robot.disconnect()

    assert tuple(obs) == STATE_OBSERVATION_KEYS
    assert [obs[f"joint_{i}.pos"] for i in range(1, 8)] == pytest.approx([0.1 * i for i in range(1, 8)])
    assert (obs["tcp.x"], obs["tcp.y"], obs["tcp.z"]) == pytest.approx((0.3, -0.1, 0.5))
    # 6D rotation: first then second column of the rotation matrix.
    assert [obs[f"tcp.r{i}"] for i in range(1, 7)] == pytest.approx([0.0, 1.0, 0.0, -1.0, 0.0, 0.0])
    assert obs["gripper.pos"] == pytest.approx(1.0)


def test_send_action_drives_the_commanded_twist(fakes):
    robot = _make_robot(use_gripper=False, jacobian_damping=1e-4, action_timeout_s=5.0)
    robot.connect()
    try:
        controller = fakes.pandas[0].controller
        sent = robot.send_action(_action(**{"tcp.vx": 0.05, "tcp.wz": -0.2}))
        twist = np.array([0.05, 0.0, 0.0, 0.0, 0.0, -0.2])

        assert [sent[key] for key in ACTION_KEYS] == pytest.approx([*twist, 1.0])
        assert _wait_for(lambda: controller.commands and np.any(controller.commands[-1]))
        np.testing.assert_allclose(_JACOBIAN @ controller.commands[-1], twist, atol=1e-5)
    finally:
        robot.disconnect()

    # The arm is left with a zero velocity command.
    np.testing.assert_array_equal(controller.commands[-1], np.zeros(7))


def test_send_action_clips_and_reports_what_was_sent(fakes):
    robot = _make_robot(max_linear_velocity=0.1, max_angular_velocity=0.5)
    robot.connect()
    try:
        sent = robot.send_action(_action(**{"tcp.vx": 1.0, "tcp.wy": 2.0, "gripper.pos": 0.2}))

        assert sent["tcp.vx"] == pytest.approx(0.1)
        assert sent["tcp.wy"] == pytest.approx(0.5)
        assert sent["gripper.pos"] == 0.0
        gripper = fakes.grippers[0]
        assert _wait_for(lambda: any(call[0] == "grasp" for call in gripper.calls))
        assert ("grasp", 0.0, 0.08, 60.0, 0.05, 0.05) in gripper.calls
        assert _wait_for(lambda: robot.get_observation()["gripper.pos"] == pytest.approx(0.25))

        # Repeating the same command does not grasp again.
        for _ in range(5):
            robot.send_action(_action(**{"gripper.pos": 0.0}))
        time.sleep(0.05)
        assert sum(call[0] == "grasp" for call in gripper.calls) == 1
    finally:
        robot.disconnect()


def test_send_action_rejects_bad_actions(fakes):
    robot = _make_robot(use_gripper=False)
    robot.connect()
    try:
        with pytest.raises(ValueError, match="Missing"):
            robot.send_action({"tcp.vx": 0.0})
        with pytest.raises(ValueError, match="non-finite"):
            robot.send_action(_action(**{"tcp.vz": float("nan")}))
    finally:
        robot.disconnect()


def test_watchdog_stops_the_arm_when_actions_stop(fakes):
    robot = _make_robot(use_gripper=False, action_timeout_s=0.05)
    robot.connect()
    try:
        controller = fakes.pandas[0].controller
        robot.send_action(_action(**{"tcp.vy": 0.05}))
        assert _wait_for(lambda: controller.commands and np.any(controller.commands[-1]))

        # No further actions: the last velocity must not persist.
        assert _wait_for(lambda: not np.any(controller.commands[-1]))
        time.sleep(0.05)
        assert not np.any(controller.commands[-1])
    finally:
        robot.disconnect()


def test_home_holds_off_velocity_commands_and_restarts_the_controller(fakes):
    robot = _make_robot(use_gripper=False, action_timeout_s=5.0)
    robot.connect()
    try:
        panda = fakes.pandas[0]
        controller = panda.controller
        robot.send_action(_action(**{"tcp.vx": 0.05}))
        assert _wait_for(lambda: controller.commands and np.any(controller.commands[-1]))

        panda.move_duration_s = 0.2
        panda.commands_during_move = 0
        panda.events.clear()
        assert robot.reset_to_initial_position()

        assert panda.events == ["move_to_start", "start_controller"]
        assert panda.commands_during_move == 0
        # The pre-home velocity is not resumed afterwards.
        count = len(controller.commands)
        assert _wait_for(lambda: len(controller.commands) > count)
        assert not np.any(controller.commands[-1])
    finally:
        robot.disconnect()


def test_control_error_restarts_the_controller(fakes):
    robot = _make_robot(use_gripper=False)
    robot.connect()
    try:
        panda = fakes.pandas[0]
        panda.events.clear()
        panda.errors.append(RuntimeError("reflex"))

        # Recovery waits one second before restarting the controller.
        assert _wait_for(lambda: "start_controller" in panda.events, timeout_s=5.0)
        assert robot._fault_count == 1
        robot.send_action(_action())
    finally:
        robot.disconnect()


def test_control_error_without_auto_recover_is_reported(fakes):
    robot = _make_robot(use_gripper=False, auto_recover=False)
    robot.connect()
    try:
        fakes.pandas[0].errors.append(RuntimeError("reflex"))
        assert _wait_for(lambda: robot._fault is not None)

        with pytest.raises(RuntimeError, match="control loop stopped"):
            robot.send_action(_action())
    finally:
        robot.disconnect()


def test_failed_connect_stops_the_controller(fakes):
    robot = _make_robot()

    def broken_gripper(hostname):
        raise RuntimeError("gripper unreachable")

    with (
        patch(f"{_MODULE}.libfranka.Gripper", broken_gripper),
        pytest.raises(RuntimeError, match="gripper unreachable"),
    ):
        robot.connect()

    assert fakes.pandas[0].events[-1] == "stop_controller"
    assert not robot.is_connected
    assert robot._panda is None
