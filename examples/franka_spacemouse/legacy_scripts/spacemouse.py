import sys
import threading
import time

import numpy as np
import panda_py
import pyspacemouse
import roboticstoolbox as rtb  # roboticstoolbox-python
from panda_py import controllers, libfranka

GRASP_BUTTON = 7
RELEASE_BUTTON = 8
HOME_BUTTON = 5

spacemouse_state = None
state_ready = threading.Event()  # set once the first SpaceMouse report has arrived
grasp_event = threading.Event()
release_event = threading.Event()
gripper_wakeup = threading.Event()
home_event = threading.Event()
# Held by whoever is commanding the arm: the velocity loop or a homing move.
arm_lock = threading.Lock()


def open_spacemouse():
    """Open the SpaceMouse and return its read function (pyspacemouse 1.x and 2.x)."""
    device = pyspacemouse.open()
    if not device:
        raise RuntimeError("Failed to open SpaceMouse")
    # 2.x returns a device object with read(); 1.x reads through the module.
    return device.read if hasattr(device, "read") else pyspacemouse.read


def spacemouse_loop(read):
    global spacemouse_state

    previous_buttons = []

    def pressed(buttons, index):
        if index >= len(buttons):
            return False
        was_down = previous_buttons[index] if index < len(previous_buttons) else 0
        return bool(buttons[index]) and not was_down

    while True:
        state = read()
        if state is not None:
            spacemouse_state = state
            state_ready.set()

            # React to the press only, not to every report while the button is held.
            buttons = list(state.buttons)
            if pressed(buttons, GRASP_BUTTON):
                grasp_event.set()
                gripper_wakeup.set()
            if pressed(buttons, RELEASE_BUTTON):
                release_event.set()
                gripper_wakeup.set()
            if pressed(buttons, HOME_BUTTON):
                home_event.set()
            previous_buttons = buttons
        # Short sleep: drains the HID buffer without spinning a CPU core.
        time.sleep(0.001)


def gripper_loop(gripper):
    while True:
        gripper_wakeup.wait()
        gripper_wakeup.clear()
        try:
            if grasp_event.is_set():
                grasp_event.clear()
                gripper.grasp(0.00, 0.08, 60.0, 0.05, 0.05)
            if release_event.is_set():
                release_event.clear()
                gripper.move(0.08, 0.12)
        except Exception as exc:
            print(f"Gripper command failed: {exc}")


def home_loop(panda, ctrl):
    while True:
        home_event.wait()
        # The velocity loop does not send commands while this lock is held.
        with arm_lock:
            try:
                panda.move_to_start()
            finally:
                panda.start_controller(ctrl)
        home_event.clear()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise RuntimeError(f"Usage: python {sys.argv[0]} <robot-hostname>")
    hostname = sys.argv[1]

    # Open the SpaceMouse first: without it there is no point in moving the robot.
    read = open_spacemouse()

    # Initialize robot hardware and controller
    ctrl = controllers.IntegratedVelocity(
        stiffness=np.array([600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0]),
        damping=np.array([50.0, 50.0, 50.0, 20.0, 20.0, 20.0, 10.0]),
    )
    panda = panda_py.Panda(hostname)

    panda.move_to_start()
    panda.start_controller(ctrl)
    gripper = libfranka.Gripper(hostname)

    threading.Thread(target=spacemouse_loop, args=(read,), daemon=True).start()
    threading.Thread(target=gripper_loop, args=(gripper,), daemon=True).start()
    threading.Thread(target=home_loop, args=(panda, ctrl), daemon=True).start()

    if not state_ready.wait(timeout=5.0):
        raise RuntimeError("No data received from the SpaceMouse")

    panda_rtb = rtb.models.Panda()

    velocity_scaling = 0.10

    try:
        with panda.create_context(frequency=1000) as ctx:
            while ctx.ok():
                if home_event.is_set():
                    # Homing in progress (or about to start): leave the arm to it.
                    continue

                state = spacemouse_state
                J = panda_rtb.jacob0(panda.q)

                cartesian_velocity = np.zeros(6)
                cartesian_velocity[1] = -state.x * velocity_scaling
                cartesian_velocity[0] = state.y * velocity_scaling
                cartesian_velocity[2] = state.z * velocity_scaling

                cartesian_velocity[3] = state.roll * 0.3
                cartesian_velocity[4] = state.pitch * 0.3
                cartesian_velocity[-1] = -state.yaw * 0.5

                vel = np.linalg.pinv(J) @ cartesian_velocity

                # Skip this tick rather than block if a homing move just took over.
                if arm_lock.acquire(blocking=False):
                    try:
                        if not home_event.is_set():
                            ctrl.set_control(vel)
                    finally:
                        arm_lock.release()
    finally:
        # The controller keeps the last velocity: zero it before leaving.
        ctrl.set_control(np.zeros(7))
        panda.stop_controller()
