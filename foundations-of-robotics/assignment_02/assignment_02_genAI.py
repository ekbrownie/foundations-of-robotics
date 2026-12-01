import numpy as np
import scipy.optimize

# ============================================================
# SECTION 3 - FORWARD KINEMATICS
# ============================================================


def HomogeneousTranRot_X(theta_x):
    """Homogeneous rotation about X. Angle is in radians."""
    c = np.cos(theta_x)
    s = np.sin(theta_x)

    return np.array([
        [1, 0, 0, 0],
        [0, c, -s, 0],
        [0, s, c, 0],
        [0, 0, 0, 1]
    ], dtype=float)


def HomogeneousTranRot_Y(theta_y):
    """Homogeneous rotation about Y. Angle is in radians."""
    c = np.cos(theta_y)
    s = np.sin(theta_y)

    return np.array([
        [c, 0, s, 0],
        [0, 1, 0, 0],
        [-s, 0, c, 0],
        [0, 0, 0, 1]
    ], dtype=float)


def HomogeneousTranRot_Z(theta_z):
    """Homogeneous rotation about Z. Angle is in radians."""
    c = np.cos(theta_z)
    s = np.sin(theta_z)

    return np.array([
        [c, -s, 0, 0],
        [s, c, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ], dtype=float)


def HomogeneousTranTranslation(x, y, z):
    """Homogeneous translation. Distances are in mm."""
    return np.array([
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ], dtype=float)


def forward_kinematics(theta_1, theta_2, theta_3, theta_4,
                       theta_5, theta_6, theta_7):
    """
    Return the end-effector homogeneous transformation T_08.

    The seven theta values correspond to the seven rotations in the
    team's eight consecutive transformation matrices. Angles are radians.
    Translation measurements are in mm.

    NOTE ABOUT T45:
    The handwritten T45 appears to represent a Y rotation with a fixed
    pi/2 angular offset. This code interprets it as Ry(theta_5 + pi/2).
    If the team's intended T45 is different, change only the T45 line.
    """

    # T01: rotation about Z
    T01 = HomogeneousTranRot_Z(theta_1)

    # T12: Rz(theta_2) with translation [0, 50, 63] mm
    T12 = (
        HomogeneousTranTranslation(0, 50, 63)
        @ HomogeneousTranRot_Z(theta_2)
    )

    # T23: Rx(theta_3) with translation [0, 38.9, 68.5] mm
    T23 = (
        HomogeneousTranTranslation(0, 38.9, 68.5)
        @ HomogeneousTranRot_X(theta_3)
    )

    # T34: Rx(theta_4) with translation [0, 32.8, 111.4] mm
    T34 = (
        HomogeneousTranTranslation(0, 32.8, 111.4)
        @ HomogeneousTranRot_X(theta_4)
    )

    # T45: assumed Ry(theta_5 + pi/2), translation [0, 0, 103 + 30]
    T45 = (
        HomogeneousTranTranslation(0, 0, 103 + 30)
        @ HomogeneousTranRot_Y(theta_5 + np.pi / 2)
    )

    # T56: Rz(theta_6) with translation [0, 0, 64] mm
    T56 = (
        HomogeneousTranTranslation(0, 0, 64)
        @ HomogeneousTranRot_Z(theta_6)
    )

    # T67: Ry(theta_7) with translation [-30, 10, 21.6] mm
    T67 = (
        HomogeneousTranTranslation(-30, 10, 21.6)
        @ HomogeneousTranRot_Y(theta_7)
    )

    # T78: fixed end-effector translation [30, 0, 87.7] mm
    T78 = HomogeneousTranTranslation(30, 0, 87.7)

    T08 = T01 @ T12 @ T23 @ T34 @ T45 @ T56 @ T67 @ T78
    return T08


# ============================================================
# SECTION 4 - FK UNIT TESTS
# ============================================================


def run_fk_unit_tests():
    # These expected matrices are hard-coded for the model above.
    test_cases = [
        (
            "FK test 1: all angles zero",
            [0, 0, 0, 0, 0, 0, 0],
            np.array([
                [0, 0, 1, 173.3],
                [0, 1, 0, 131.7],
                [-1, 0, 0, 375.9],
                [0, 0, 0, 1]
            ], dtype=float)
        ),
        (
            "FK test 2: theta_1 = pi/2",
            [np.pi / 2, 0, 0, 0, 0, 0, 0],
            np.array([
                [0, -1, 0, -131.7],
                [0, 0, 1, 173.3],
                [-1, 0, 0, 375.9],
                [0, 0, 0, 1]
            ], dtype=float)
        ),
        (
            "FK test 3: theta_2 = pi/2, theta_3 = -pi/2",
            [0, np.pi / 2, -np.pi / 2, 0, 0, 0, 0],
            np.array([
                [1, 0, 0, -283.3],
                [0, 0, 1, 223.3],
                [0, -1, 0, 88.7],
                [0, 0, 0, 1]
            ], dtype=float)
        ),
        (
            "FK test 4: theta_4 = pi/2, theta_5 = -pi/2",
            [0, 0, 0, np.pi / 2, -np.pi / 2, 0, 0],
            np.array([
                [1, 0, 0, 0],
                [0, 0, -1, -184.6],
                [0, 1, 0, 252.9],
                [0, 0, 0, 1]
            ], dtype=float)
        ),
        (
            "FK test 5: theta_6 = pi/2, theta_7 = pi/2",
            [0, 0, 0, 0, 0, np.pi / 2, np.pi / 2],
            np.array([
                [-1, 0, 0, 55.6],
                [0, 0, 1, 179.4],
                [0, 1, 0, 385.9],
                [0, 0, 0, 1]
            ], dtype=float)
        )
    ]

    for name, angles, expected in test_cases:
        actual = forward_kinematics(*angles)
        passed = np.allclose(actual, expected, atol=1e-6)
        print(name, "PASS" if passed else "FAIL")

        if not passed:
            print("Expected:\n", expected)
            print("Actual:\n", actual)


# ============================================================
# SECTION 5 - INVERSE KINEMATICS
# ============================================================


def _ik_position_error(theta, x_des, y_des, z_des):
    """Squared Cartesian position error used by the optimizer."""
    T = forward_kinematics(*theta)
    position = T[0:3, 3]
    desired = np.array([x_des, y_des, z_des], dtype=float)
    error = desired - position
    return error.dot(error)


def inverse_kinematics_position(x_des, y_des, z_des, initial_guess=None):
    """
    Numerically solve position-only inverse kinematics.

    Returns
    -------
    theta : numpy.ndarray
        Seven joint/base angles in radians.
    solution_found : bool
        True when the final Cartesian position error is sufficiently small.

    The optional initial_guess is useful because this 7-angle model is
    redundant for a 3D position target, so multiple valid IK solutions can
    exist for the same x_des, y_des, z_des.
    """

    if initial_guess is None:
        initial_guess = np.zeros(7)
    else:
        initial_guess = np.asarray(initial_guess, dtype=float)

    if initial_guess.shape != (7,):
        raise ValueError("initial_guess must contain exactly 7 angles")

    # Generic joint limits used for the numerical search.
    # Replace these with measured/official limits if your team has them.
    bounds = [(-np.pi, np.pi)] * 7

    result = scipy.optimize.minimize(
        _ik_position_error,
        initial_guess,
        args=(x_des, y_des, z_des),
        method="L-BFGS-B",
        bounds=bounds
    )

    theta = result.x
    T = forward_kinematics(*theta)
    actual_position = T[0:3, 3]
    desired_position = np.array([x_des, y_des, z_des], dtype=float)
    position_error = np.linalg.norm(actual_position - desired_position)

    # A 0.01 mm threshold is intentionally strict here.
    solution_found = position_error < 1e-2

    return theta, solution_found


# ============================================================
# SECTION 6 - IK UNIT TESTS
# ============================================================


def run_ik_unit_tests():
    # --------------------------------------------------------
    # Test 1: reachable position / one valid solution returned
    # --------------------------------------------------------
    target_1 = np.array([173.3, 131.7, 375.9])
    theta_1, found_1 = inverse_kinematics_position(*target_1)
    pos_1 = forward_kinematics(*theta_1)[0:3, 3]
    pass_1 = found_1 and np.allclose(pos_1, target_1, atol=1e-2)
    print("IK test 1: one valid solution", "PASS" if pass_1 else "FAIL")

    # --------------------------------------------------------
    # Test 2: unreachable target / zero solutions expected
    # --------------------------------------------------------
    target_2 = np.array([10000.0, 10000.0, 10000.0])
    theta_2, found_2 = inverse_kinematics_position(*target_2)
    pass_2 = not found_2
    print("IK test 2: zero solutions", "PASS" if pass_2 else "FAIL")

    # --------------------------------------------------------
    # Test 3: many solutions
    # Same target, two different starting guesses. Because this is
    # position-only IK with 7 variables, different joint solutions can
    # reach the same Cartesian point.
    # --------------------------------------------------------
    target_3 = np.array([173.3, 131.7, 375.9])

    guess_a = np.zeros(7)
    guess_b = np.array([1, -1, 1, -1, 1, -1, 1], dtype=float)

    theta_a, found_a = inverse_kinematics_position(*target_3,
                                                   initial_guess=guess_a)
    theta_b, found_b = inverse_kinematics_position(*target_3,
                                                   initial_guess=guess_b)

    pos_a = forward_kinematics(*theta_a)[0:3, 3]
    pos_b = forward_kinematics(*theta_b)[0:3, 3]

    distinct_solutions = not np.allclose(theta_a, theta_b, atol=1e-3)

    pass_3 = (
        found_a
        and found_b
        and np.allclose(pos_a, target_3, atol=1e-2)
        and np.allclose(pos_b, target_3, atol=1e-2)
        and distinct_solutions
    )
    print("IK test 3: many solutions", "PASS" if pass_3 else "FAIL")

    # --------------------------------------------------------
    # Test 4: FK -> IK round trip for another reachable point
    # --------------------------------------------------------
    known_theta_4 = np.array([0.2, -0.4, 0.3, -0.2, 0.1, 0.5, -0.3])
    target_4 = forward_kinematics(*known_theta_4)[0:3, 3]

    theta_4, found_4 = inverse_kinematics_position(
        *target_4,
        initial_guess=known_theta_4
    )
    pos_4 = forward_kinematics(*theta_4)[0:3, 3]
    pass_4 = found_4 and np.allclose(pos_4, target_4, atol=1e-2)
    print("IK test 4: FK/IK round trip A", "PASS" if pass_4 else "FAIL")

    # --------------------------------------------------------
    # Test 5: second FK -> IK round trip
    # --------------------------------------------------------
    known_theta_5 = np.array([-0.7, 0.3, -0.5, 0.6, -0.4, 0.2, 0.8])
    target_5 = forward_kinematics(*known_theta_5)[0:3, 3]

    theta_5, found_5 = inverse_kinematics_position(
        *target_5,
        initial_guess=known_theta_5
    )
    pos_5 = forward_kinematics(*theta_5)[0:3, 3]
    pass_5 = found_5 and np.allclose(pos_5, target_5, atol=1e-2)
    print("IK test 5: FK/IK round trip B", "PASS" if pass_5 else "FAIL")


# ============================================================
# MAIN
# ============================================================

if __name__ == "__main__":
    print("Running FK unit tests...")
    run_fk_unit_tests()

    print("\nRunning IK unit tests...")
    run_ik_unit_tests()


# ============================================================
# SECTION 7 - GENAI REFLECTION
# ============================================================

# 1. Time to complete steps without GenAI tools: 12 hours (seperated by days)
#
# 2. Time to complete steps with GenAI tools: 20 minutes
#
# 3. Description of how GenAI tools were used:
#    GenAI was used to translate the homogeneous transformation matrices we made into Python, construct the forward-kinematics
#    chain, create numerical inverse kinematics using scipy.optimize, and
#    propose FK and IK unit tests. Number of corrections made: 0.

#   We had GenAi help us come up with values for unit tests. We did this so we could understand better what different values to 
#   add since unit tests are a little foreign to us. 


# 4. What worked with GenAI tools: Everything!
#
# 5. What did not work with GenAI tools: Everything worked. However, we gave it context of the assignment and our written out transformation matrices.
