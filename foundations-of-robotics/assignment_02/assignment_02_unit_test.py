import math
import numpy as np
import assignment_02.assignment_02 as assignment_02

TOLERANCE  = 0.001

def unit_test(theta_1, theta_2, theta_3, theta_4, theta_5, theta_6, theta_7, ee_position, ee_R, test_number):
    base_pos = [0,0,0]
    FK = assignment_02.forward_kinematics(base_pos, [theta_1, theta_2, theta_3, theta_4, theta_5, theta_6, theta_7])

    # Check position tolerance
    ee_position_FK = FK[0:3,3] 
    error = np.linalg.norm(ee_position_FK - ee_position)    
    if error > TOLERANCE:
        print(" Failed unit test number ", test_number, " with position error ", error, "for output ", ee_position_FK)
        return False
    
    # Check rotation tolerance
    ee_rotation_FK = FK[0:3,0:3] 
    eye_FK = ee_rotation_FK @ np.linalg.inv(ee_R)
    diff = np.identity(3) - eye_FK

    error = np.linalg.norm(diff)    
    if error > TOLERANCE:
        print(" Failed unit test number ", test_number, " with rotation error ", error, "for output ", ee_rotation_FK)
        return False

    print(" Passed unit test number ", test_number)
    return True


test_input_output_list = [

    # Test 1: all joint angles = 0
    [0, 0, 0, 0, 0, 0, 0,
     np.array([173.3, 119.7, 375.9]),
     np.array([
         [ 0, 0, 1],
         [ 0, 1, 0],
         [-1, 0, 0]
     ])],

    # Test 2: theta_2 = pi/2
    [0, math.pi/2, 0, 0, 0, 0, 0,
     np.array([-69.7, 223.3, 375.9]),
     np.array([
         [ 0, -1, 0],
         [ 0,  0, 1],
         [-1,  0, 0]
     ])],

    # Test 3: theta_3 = pi/2
    [0, 0, math.pi/2, 0, 0, 0, 0,
     np.array([173.3, -157.5, 164.3]),
     np.array([
         [0, 0,  1],
         [1, 0,  0],
         [0, 1,  0]
     ])],

    # Test 4: theta_5 = pi/2
    [0, 0, 0, 0, math.pi/2, 0, 0,
     np.array([0.0, 119.7, 202.6]),
     np.array([
         [-1, 0,  0],
         [ 0, 1,  0],
         [ 0, 0, -1]
     ])],

    # Test 5: theta_7 = pi/2
    [0, 0, 0, 0, 0, 0, math.pi/2,
     np.array([55.6, 119.7, 318.2]),
     np.array([
         [-1, 0,  0],
         [ 0, 1,  0],
         [ 0, 0, -1]
     ])]
]

# ================= IK UNIT TESTS =================

def unit_test_IK(x_des, solution_expected, test_number):
    theta, solution_found = assignment_02.inverse_kinematics_position(x_des)

    if solution_found != solution_expected:
        print(" Failed IK unit test number ", test_number,
              "- expected solution:", solution_expected,
              "but got:", solution_found)
        return False

    # If no solution is expected, we are done
    if not solution_expected:
        print(" Passed IK unit test number ", test_number)
        return True

    # If a solution was found, use FK to make sure it reaches x_des
    base_pos = [0, 0, 0]
    FK = assignment_02.forward_kinematics(base_pos, theta)

    ee_position_FK = FK[0:3, 3]

    error = np.linalg.norm(ee_position_FK - x_des)

    if error > TOLERANCE:
        print(" Failed IK unit test number ", test_number,
              " with position error ", error)
        return False

    print(" Passed IK unit test number ", test_number)
    return True


ik_test_list = [
    # Test 1: many possible IK solutions
    [np.array([200, 100, 370]), True],

    # Test 2: many possible IK solutions
    [np.array([150, 100, 300]), True],

    # Test 3: many possible IK solutions
    [np.array([100, 150, 300]), True],

    # Test 4: 0 solutions - point is outside robot workspace
    [np.array([1000, 1000, 1000]), False],

    # Test 5: 1 solution
    [np.array([173.3, 119.7, 375.9]), True]
]


print("")
print("Running IK unit tests for assignment 2.2b:")

num_test_successes = 0
test_number = 1

for row in ik_test_list:
    x_des = row[0]
    solution_expected = row[1]

    if unit_test_IK(x_des, solution_expected, test_number):
        num_test_successes += 1

    test_number += 1

print("---------------")
print("")
print("Num successful IK tests = ",
      num_test_successes, " / ", len(ik_test_list))
print("")

######################### MAIN ##########################
print("Running unit tests for FK")
num_test_successes = 0
test_number = 1
for row in test_input_output_list:
    theta_1 = row[0]
    theta_2 = row[1]
    theta_3 = row[2]
    theta_4 = row[3]
    theta_5 = row[4]
    theta_6 = row[5]
    theta_7 = row[6]
    ee_position = row[7]
    ee_R= row[8]
    if unit_test(theta_1, theta_2, theta_3, theta_4, theta_5, theta_6, theta_7, ee_position, ee_R, test_number):
        num_test_successes += 1
    test_number += 1

print("---------------")
print("")
print("Num successful tests = ",num_test_successes, " / ", len(test_input_output_list))
print("")

