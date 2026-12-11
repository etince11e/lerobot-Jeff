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

from ..config import TeleoperatorConfig

SPACEMOUSE_AXES = ("x", "y", "z", "roll", "pitch", "yaw")


def parse_axis(spec: str) -> tuple[str, float]:
    """Parse an axis spec such as ``"y"`` or ``"-x"`` into ``(axis name, sign)``."""

    spec = spec.strip()
    sign = -1.0 if spec.startswith("-") else 1.0
    axis = spec.lstrip("+-")
    if axis not in SPACEMOUSE_AXES:
        raise ValueError(f"Unknown SpaceMouse axis {spec!r}; expected one of {SPACEMOUSE_AXES}")
    return axis, sign


@TeleoperatorConfig.register_subclass("spacemouse")
@dataclass
class SpaceMouseTeleopConfig(TeleoperatorConfig):
    """Configuration for a 3Dconnexion SpaceMouse used as a Cartesian velocity teleoperator.

    The teleoperator outputs an end-effector twist (``tcp.vx`` ... ``tcp.wz``) and a
    latched gripper command (``gripper.pos``, 1 = open).
    """

    id: str = "spacemouse"

    # Device name as reported by pyspacemouse (e.g. "SpaceMouse Pro"). `None`
    # opens the first supported device. `device_index` selects among several
    # identical devices.
    device: str | None = None
    device_index: int = 0

    # Velocity at full deflection: m/s for the three translations.
    translation_scale: float = 0.10
    # rad/s at full deflection for rotation about the base x, y and z axes.
    rotation_scale: list[float] = field(default_factory=lambda: [0.3, 0.3, 0.5])
    enable_rotation: bool = True

    # Which SpaceMouse axis drives each robot axis, with an optional "-" to flip it.
    # Order: robot x, y, z (translation) and rotation about x, y, z.
    translation_axes: list[str] = field(default_factory=lambda: ["y", "-x", "z"])
    rotation_axes: list[str] = field(default_factory=lambda: ["roll", "pitch", "-yaw"])

    # Normalised deflections below this are treated as zero.
    deadzone: float = 0.02

    # Button indices in the pyspacemouse `buttons` list. `None` disables a
    # button. The defaults are BTN_3 / BTN_4 / BTN_1 on a SpaceMouse Pro; a
    # two-button SpaceMouse (Compact, Wireless) needs e.g. 0 / 1 / None.
    grasp_button: int | None = 7
    release_button: int | None = 8
    home_button: int | None = 5

    # The HID buffer must be drained quickly or the readings lag behind the hand.
    poll_period_s: float = 0.001
    # Output zero when the reader thread has not completed a read for this long.
    stale_timeout_s: float = 0.5

    def __post_init__(self):
        if len(self.translation_axes) != 3 or len(self.rotation_axes) != 3:
            raise ValueError("translation_axes and rotation_axes must each have 3 elements")
        for spec in (*self.translation_axes, *self.rotation_axes):
            parse_axis(spec)
        if len(self.rotation_scale) != 3:
            raise ValueError(f"rotation_scale must have 3 elements, got {len(self.rotation_scale)}")
        for name, value in (
            ("translation_scale", self.translation_scale),
            *((f"rotation_scale[{i}]", v) for i, v in enumerate(self.rotation_scale)),
        ):
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and non-negative, got {value}")
        if not 0.0 <= self.deadzone < 1.0:
            raise ValueError(f"deadzone must be in [0, 1), got {self.deadzone}")
        for name in ("poll_period_s", "stale_timeout_s"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive, got {value}")
        buttons = [b for b in (self.grasp_button, self.release_button, self.home_button) if b is not None]
        if any(b < 0 for b in buttons):
            raise ValueError(f"Button indices must be non-negative, got {buttons}")
        if len(set(buttons)) != len(buttons):
            raise ValueError(f"grasp/release/home buttons must be distinct, got {buttons}")
