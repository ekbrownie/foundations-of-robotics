import numpy as np
import math
import scipy
import matplotlib.pyplot as plt


def HomogeneousTranRot_X(theta_x,):
    c = np.cos(theta_x)
    s = np.sin(theta_x)
    
    R = np.eye(4)
    R[1, 1] = c
    R[1, 2] = -s
    R[2, 1] = s
    R[2, 2] = c
    return R

def HomogeneousTranRot_Y(theta_y):
    c = np.cos(theta_y)
    s = np.sin(theta_y)

    R = np.eye(4)
    R[0,0] = c
    R[0,2] = s
    R[2,0] = -s
    R[2,2] = c
    return R


def HomogeneousTranRot_Z(theta_z):
    c = np.cos(theta_z)
    s = np.sin(theta_z)

    R = np.eye(4)
    R[0,0] = c
    R[0,1] = -s
    R[1,0] = s
    R[1,1] = c
    return R


def HomogeneousTranTranslation(base_pos): 
    T = np.eye(4)

    T[0,3] = base_pos[0]
    T[1,3] = base_pos[1]
    T[2,3] = base_pos[2]
    return T


l0 = 50
l1 = 63
l2 = 36.9
l3 = 68.5
l4 = 111.4
l5 = 32.8
l6 = 103
l7 = 30
l8 = 64
l9 = 30
l10 = 21.6
l11 = 87.7


def forward_kinematics(base_pos,theta):
    theta_b = theta[0]
    theta_1 = theta[1]
    theta_2 = theta[2]
    theta_3 = theta[3]
    theta_4 = theta[4]
    theta_5 = theta[5]
    theta_6 = theta[6]


    T01 = HomogeneousTranTranslation(base_pos) @ HomogeneousTranRot_Z(theta_b)
    
    T12 = HomogeneousTranTranslation([0, l0, l1]) @ HomogeneousTranRot_Z(theta_1)

    T23 = HomogeneousTranTranslation([0, l2, l3]) @ HomogeneousTranRot_X(theta_2)

    T34 = HomogeneousTranTranslation([0, l5, l4]) @ HomogeneousTranRot_X(theta_3)

    T45 = HomogeneousTranTranslation([0, 0, l6+l7]) @ HomogeneousTranRot_Y(np.pi / 2) @  HomogeneousTranRot_Y(theta_4)

    T56 = HomogeneousTranTranslation([0, 0, l8]) @ HomogeneousTranRot_Z(theta_5)

    T67 = HomogeneousTranTranslation([-l9, 0, l10]) @ HomogeneousTranRot_Y(theta_6)

    T78 = HomogeneousTranTranslation([l9, 0, l11]) 


    T_fk = T01 @ T12 @ T23 @ T34 @ T45 @ T56 @ T67 @ T78

    # x_fk = T_fk[0, 3]
    # y_fk = T_fk[1, 3]
    # z_fk = T_fk[2, 3]

    # return np.array([x_fk, y_fk, z_fk])
    return T_fk

def get_error_leg(theta, x_des):
    base_pos = [0,0,0]
    matrix= forward_kinematics(base_pos, theta)
    x= np.array([matrix[0,3], matrix[1,3], matrix[2,3]])
    error = x_des-x
    return error.dot(error)


def inverse_kinematics_position(x_des):
    x_0 = np.array([0,0,0,0,0,0,0])
    res= scipy.optimize.minimize(get_error_leg, x_0, args= (x_des))
    theta = res.x
    solution_found = res.fun < 0.001

    return theta, solution_found


## Main ##
x_des = np.array([200, 100, 370])
base_pos = [0,0,0]
theta, result = inverse_kinematics_position(x_des)
print("IK solution for leg angles: ", theta, 'with error: ', get_error_leg(theta, x_des))
print("Desired:", x_des)
print("Result if IK worked", result)
print("FK result:", forward_kinematics(base_pos, theta))
# plot_leg(theta)

