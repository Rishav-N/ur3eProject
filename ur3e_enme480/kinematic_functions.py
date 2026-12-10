import numpy as np
import sys
import math

class KinematicFunctions():


    def calculate_dh_transform(self, joint_positions):

        ################## YOUR CODE STARTS HERE ###################################
        # Calculate the FINAL TRANSFORMATION MATRIX here using DH parameters

        # Insert intermediate transformation matrices here ....
        base_angle = 2.35619449  # radians
        base_transform = np.array([
            [1.0, 0.0, 0.0, 0.21213 * math.cos(base_angle)],
            [0.0, 1.0, 0.0, 0.21213 * math.sin(base_angle)],
            [0.0, 0.0, 1.0, 0.010],
            [0.0, 0.0, 0.0, 1.0],
        ])

        # Standard DH: (a in metres, alpha in radians, d in metres, theta in radians).
        # Rows 1-6 use the six joint angles; row 7 is a fixed tool transform.
        # Standard DH puts joint i about z_(i-1): the first twist must
        # separate the shoulder-pan and shoulder-lift axes.
        # Use the corrected user frame assignment; all angular constants are radians.
        # Base height 0.010 + joint-1 height 0.152 = world height 0.162 m.
        dh_params = [
            (0.0, -math.pi / 2, 0.152, joint_positions[0]),
            (0.244, 0.0, 0.120, joint_positions[1]),
            (0.213, 0.0, -0.093, joint_positions[2]),
            (0.0, math.pi / 2, -0.104, joint_positions[3] + math.pi / 2),
            (0.0, math.pi / 2, -0.083, joint_positions[4] + math.pi),
            (0.0, 0.0, 0.0, joint_positions[5]),
            (0.0, 0.0, -0.092, 0.0),
        ]

        # Final transformation matrix
        transform = base_transform.copy()
        for a, alpha, d, theta in dh_params:
            ct, st = math.cos(theta), math.sin(theta)
            ca, sa = math.cos(alpha), math.sin(alpha)
            transform = transform @ np.array([
                [ct, -st * ca, st * sa, a * ct],
                [st, ct * ca, -ct * sa, a * st],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ])

        ################################ YOUR CODE ENDS HERE #########################
        # self.get_logger().info(f'Your DH Transformation Matrix:\n{transform}')
        self.get_logger().info(f'Your DH Transformation Matrix:\n{transform}')

        return transform


    def inverse_kinematics(self, xWgrip, yWgrip, zWgrip, yaw_WgripDegree):
        
        return_value = np.array([0, 0, 0, 0, 0, 0])

        ####################################### Your Code Starts Here #######################################
        
        # TODO: Function that calculates an elbow up inverse kinematics solution for the UR3

        # Link Measurements
        L1 = 0.244
        L2 = 0.213
        D4 = 0.131
        D5 = 0.083

        # Step 1: find gripper position relative to the base of UR3,
        # and set theta_5 equal to -pi/2
        
        x_grip = xWgrip + 0.15
        y_grip = yWgrip - 0.15 
        z_grip = zWgrip - 0.01 
        
        theta_5 = -(np.pi/2)


        # Step 2: find x_cen, y_cen, z_cen
        
        yaw = np.deg2rad(yaw_WgripDegree)
        
        x_cen = x_grip - 0.0535 * np.cos(yaw)
        y_cen = y_grip - 0.0535 * np.sin(yaw)
        z_cen = z_grip


        # Step 3: find theta_1
        
        r = np.sqrt(x_cen**2 + y_cen**2)

        if r < D4:
            raise ValueError(f"Position not possible: r={r:.4f} m")

        theta_big = np.arctan2(y_cen, x_cen)
        theta_small = np.arcsin(0.131 / r)

        theta_1 = theta_big - theta_small


        # Step 4: find theta_6 

        theta_6 = np.pi / 2 - yaw + theta_1

        # Step 5: find x3_end, y3_end, z3_end
        
        r = np.sqrt(x_cen**2 + y_cen**2)

        r_3end = np.sqrt(r**2 - 0.131**2) - 0.083

        x_3end = r_3end * np.cos(theta_1)
        y_3end = r_3end * np.sin(theta_1)
        z_3end = z_cen + 0.151


        # Step 6: find theta_2, theta_3, theta_4

        r = np.sqrt(x_3end**2 + y_3end**2)
        h = z_3end - 0.152
        D = np.sqrt(r**2 + h**2)
        
        # check arm reachability
        if D < abs(L1 - L2) or D > (L1 + L2):
            raise ValueError(f"Target is outside IK workspace. D={D:.4f} m, valid rage is {abs(L1-L2):.4f} to {L1+L2:.4f} m.")

        theta_2_p1 = np.arctan2(h, r)
        cos_theta2_p2 = (0.244**2 + D**2 - 0.213**2) / (2 * 0.244 * D)

        theta_2_p2 = np.arccos(np.clip(cos_theta2_p2, -1.0, 1.0))
        
        theta_2 =  -(theta_2_p1 + theta_2_p2)
        
        cos_theta3 = (D**2 - 0.244**2 - 0.213**2) / (2 * 0.244 * 0.213)
        theta_3 = np.arccos(np.clip(cos_theta3, -1.0, 1.0))
        
        theta_4 = -theta_2 - theta_3

        ##### Your Code Ends Here #####

        # print theta values (in degree) calculated from inverse kinematics
        
        print("Your Joint Angles: ")
        print(str(theta_1*180/np.pi) + " " + str(theta_2*180/np.pi) + " " + \
                str(theta_3*180/np.pi) + " " + str(theta_4*180/np.pi) + " " + \
                str(theta_5*180/np.pi) + " " + str(theta_6*180/np.pi))

        # obtain return_value from forward kinematics function
        return_value = [theta_1, theta_2, theta_3, theta_4, theta_5, theta_6]

        return return_value 
