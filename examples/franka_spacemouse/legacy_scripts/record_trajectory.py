import time

import numpy as np
import panda_py
import pandas as pd
import python_tools_utils
import roboticstoolbox as rtb  # roboticstoolbox-python
from panda_py import controllers

hostname = ""
to_replay = True
to_save = False
output_path = ""

if __name__ == "__main__":
    if not hostname:
        raise SystemExit("Set `hostname` at the top of this script to the robot's IP address.")
    if to_save and not output_path:
        raise SystemExit("Set `output_path` at the top of this script before saving.")

    panda = panda_py.Panda(hostname)

    panda.move_to_start()

    try:
        user_input = input("Please enter a number of seconds to record for: ")
        user_integer = int(user_input)
    except ValueError:
        print("Error: Please enter a valid integer number. Defaulting to 10 seconds.")
        user_integer = 10

    input(f"Next, teach a trajectory for {user_integer} seconds. Press enter to begin.")
    time.sleep(5)
    panda.teaching_mode(True)
    panda.enable_logging(user_integer * 1000)
    time.sleep(user_integer)
    panda.teaching_mode(False)

    # Take the log once, right after teaching. The log buffer keeps filling while
    # the robot runs, so reading it again after the replay would return the
    # replayed motion instead of the taught one.
    log = panda.get_log()
    q = log["q"]
    dq = log["dq"]
    if len(q) == 0:
        raise SystemExit("No trajectory was logged.")

    if to_replay:
        input("Press enter to go back to first position")
        time.sleep(1)
        panda.move_to_joint_position(q[0])
        input("Press enter to replay trajectory")
        time.sleep(1)

        i = 0
        ctrl = controllers.JointPosition()
        panda.start_controller(ctrl)
        with panda.create_context(frequency=1000, max_runtime=user_integer) as ctx:
            # The logger can skip samples, so the log may hold fewer entries than
            # the context runs ticks: stop at the end of the log.
            while ctx.ok() and i < len(q):
                ctrl.set_control(q[i], dq[i])
                i += 1
        panda.stop_controller()

    if to_save:
        # Convert the list to a NumPy array
        joint_positions_array = np.array(q)
        print(f"Waypoints: {len(joint_positions_array)}")

        # Filter stuck positions, change threshold if desired
        joint_positions_array = python_tools_utils.filter_stuck_positions(
            joint_positions_array, threshold=0.0001
        )
        print(f"Waypoints filtered: {len(joint_positions_array)}")

        # Create roboticstoolbox model
        robot = rtb.models.Panda()

        # Initialize empty numpy arrays
        cartesian_positions = np.empty((len(joint_positions_array), 3))
        quaternions = np.empty((len(joint_positions_array), 4))

        for i in range(len(joint_positions_array)):
            if i % 100 == 0:
                print(i)
            # Perform forward kinematics
            q_vec = joint_positions_array[i, :]
            fkine_res = robot.fkine(q_vec)

            # Extract data, fix roboticstoolbox gripper dislocation
            cartesian_positions[i] = fkine_res.t
            cartesian_positions[i] = -fkine_res.R[:, 2] * 0.1034 + cartesian_positions[i]

            # Calculate quaternion
            quaternions[i] = python_tools_utils.rotation_matrix_to_quaternion(fkine_res.R)

        # Save data into .csv file in format: [cartesian positions,  quaternions]
        header = ["x", "y", "z", "qx", "qy", "qz", "qw"]
        pos_norms = np.concatenate((cartesian_positions, quaternions), 1)
        positions_normals_df = pd.DataFrame(pos_norms, columns=header)
        positions_normals_df.to_csv(output_path, index=False)
