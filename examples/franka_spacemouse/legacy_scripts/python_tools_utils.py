import numpy as np
from scipy.spatial.transform import Rotation


def rotation_matrix_to_quaternion(rotation_matrix):
    """
    Implement a function transforms rotational matrix to quaternion.

    Argument:
    rotation_matrix -- A numpy matrix of shape (3, 3)

    Returns:
    quaternion -- The quaternion vector stored as numpy array of shape (4,). Quaternion scalar stored as last.
    """

    # Ensure the input matrix is a valid rotation matrix
    if not np.allclose(np.linalg.det(rotation_matrix), 1.0):
        raise ValueError("Input matrix is not a valid rotation matrix.")

    # Convert the rotation matrix to a quaternion
    rotation = Rotation.from_matrix(rotation_matrix)
    quaternion = rotation.as_quat()

    return quaternion


def normalize_rows(x):
    """
    A function that normalizes each row of the matrix x (to have unit length).

    Argument:
    x -- A numpy matrix of shape (n, m)

    Returns:
    x -- The normalized (by row) numpy matrix. You are allowed to modify x.
    """

    # Compute x_norm as the norm 2 of x. Use np.linalg.norm(..., ord = 2, axis = ..., keepdims = True)
    x_norm = np.linalg.norm(x, axis=1, keepdims=True)

    # Divide x by its norm.
    x = x / x_norm

    return x


def filter_stuck_positions(joint_positions_array, threshold=0.0001):
    """
    A function that tries to filter out positions are similar given threshold.

    Arguments:
    joint_positions_array -- A numpy matrix of shape (n, 7)
    threshold -- A double value

    Returns:
    filtered_positions -- The filtered positions by threshold. A numpy array of shape (m, 7), where m <= n.
    """

    # Convert to a NumPy array if it's not already
    joint_positions_array = np.array(joint_positions_array)

    # Calculate the absolute difference between consecutive waypoints
    diff = np.abs(np.diff(joint_positions_array, axis=0))

    # Sum the absolute differences along the joint axis
    diff_sum = np.sum(diff, axis=1)

    # Find indices where the sum of absolute differences is greater than the threshold
    non_stuck_indices = np.where(diff_sum > threshold)[0]

    # Add the last waypoint since it's not covered by the differences
    non_stuck_indices = np.append(non_stuck_indices, len(joint_positions_array) - 1)

    # Extract the non-stuck waypoints
    filtered_positions = joint_positions_array[non_stuck_indices]

    return filtered_positions
