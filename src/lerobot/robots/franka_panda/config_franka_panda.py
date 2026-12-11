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

import math
from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig

from ..config import RobotConfig

NUM_JOINTS = 7


@dataclass
class FrankaPandaConfig:
    """Configuration for a Franka Emika Panda (FER) driven through ``panda_py``.

    The robot is commanded with an end-effector twist expressed in the robot base
    frame. A background thread converts the latest twist to joint velocities with
    the libfranka Jacobian and feeds ``panda_py``'s ``IntegratedVelocity`` controller.
    """

    # Hostname or IP address of the Franka control box (FCI must be activated in Desk).
    hostname: str

    # Hostname of the Franka Hand. Defaults to ``hostname``.
    gripper_hostname: str | None = None
    use_gripper: bool = True

    # Joint impedance gains of the IntegratedVelocity controller.
    stiffness: list[float] = field(default_factory=lambda: [600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0])
    damping: list[float] = field(default_factory=lambda: [50.0, 50.0, 50.0, 20.0, 20.0, 20.0, 10.0])

    # Rate of the background thread that maps the commanded twist to joint velocities.
    control_rate_hz: float = 200.0

    # The controller keeps integrating the last commanded velocity, so the arm would
    # keep moving if the teleoperation loop stalled. When no action has arrived for
    # this long, the commanded twist is replaced by zero.
    action_timeout_s: float = 0.2

    # Safety limits applied to every action before it is executed. The clipped
    # action is what `send_action` returns (and therefore what gets recorded).
    max_linear_velocity: float = 0.25  # m/s, norm of (vx, vy, vz)
    max_angular_velocity: float = 1.0  # rad/s, norm of (wx, wy, wz)
    max_joint_velocity: float = 1.0  # rad/s, per joint; the whole vector is scaled down

    # Damping factor of the damped-least-squares Jacobian inverse. 0 gives the
    # plain pseudo-inverse, which produces very large joint velocities near
    # singularities.
    jacobian_damping: float = 0.05

    # Restart the controller automatically after a libfranka reflex/error.
    auto_recover: bool = True

    # Joint configuration used by `reset_to_initial_position()` (the SpaceMouse home
    # button) and at connect time. `None` uses panda_py's `move_to_start()` pose.
    start_position: list[float] | None = None
    move_to_start_on_connect: bool = True
    start_speed_factor: float = 0.2

    # Franka Hand. The action `gripper.pos` is in [0, 1] (1 = open) and is executed
    # as a binary command: below `gripper_threshold` the hand grasps, otherwise it opens.
    gripper_threshold: float = 0.5
    gripper_max_width: float = 0.08  # m, used to normalise the observed width
    gripper_open_width: float = 0.08  # m
    gripper_open_speed: float = 0.12  # m/s
    gripper_grasp_width: float = 0.0  # m
    gripper_grasp_speed: float = 0.08  # m/s
    gripper_grasp_force: float = 60.0  # N
    gripper_epsilon_inner: float = 0.05  # m
    gripper_epsilon_outer: float = 0.05  # m
    open_gripper_on_connect: bool = True
    # Period of the gripper width read-out while the hand is idle. panda_py's
    # `Gripper.read_once()` holds the GIL while it waits for a state packet, so
    # polling much faster than this can starve the arm control thread. `None`
    # disables the read-out; `gripper.pos` then reports the commanded state.
    gripper_poll_period_s: float | None = 0.2

    # cameras
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self):
        for name in ("stiffness", "damping"):
            values = getattr(self, name)
            if len(values) != NUM_JOINTS:
                raise ValueError(f"{name} must have {NUM_JOINTS} elements, got {len(values)}")
            if any(not math.isfinite(v) or v < 0 for v in values):
                raise ValueError(f"{name} must contain finite non-negative values, got {values}")
        if self.start_position is not None and len(self.start_position) != NUM_JOINTS:
            raise ValueError(
                f"start_position must have {NUM_JOINTS} elements, got {len(self.start_position)}"
            )
        for name in (
            "control_rate_hz",
            "action_timeout_s",
            "max_linear_velocity",
            "max_angular_velocity",
            "max_joint_velocity",
            "start_speed_factor",
            "gripper_max_width",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive, got {value}")
        if self.gripper_poll_period_s is not None and (
            not math.isfinite(self.gripper_poll_period_s) or self.gripper_poll_period_s <= 0
        ):
            raise ValueError(
                f"gripper_poll_period_s must be positive when set, got {self.gripper_poll_period_s}"
            )
        if not math.isfinite(self.jacobian_damping) or self.jacobian_damping < 0:
            raise ValueError(f"jacobian_damping must be non-negative, got {self.jacobian_damping}")
        if not 0.0 < self.gripper_threshold < 1.0:
            raise ValueError(f"gripper_threshold must be in (0, 1), got {self.gripper_threshold}")


@RobotConfig.register_subclass("franka_panda")
@dataclass
class FrankaPandaRobotConfig(RobotConfig, FrankaPandaConfig):
    """Registered configuration for the Franka Panda robot.

    The Panda needs no LeRobot calibration (``is_calibrated`` is always true); the
    inherited ``calibration_dir`` option is unused.
    """

    def __post_init__(self):
        FrankaPandaConfig.__post_init__(self)
        RobotConfig.__post_init__(self)
