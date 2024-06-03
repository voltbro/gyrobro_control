#!/usr/bin python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState, Imu

from pyrr import Quaternion
from scipy.spatial.transform import Rotation

import numpy as np
import time

LEFT = 0
RIGHT = 1

X = 0
Y = 1
Z = 2

ROLL = 0
PITCH = 1
YAW = 2

I_THETA = 0
THETA = 1
PSI = 2
D_THETA = 3
D_PSI = 4
PHI = 5
D_PHI = 6

class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        # create publishers
        self.left_wheel_pub = self.create_publisher(Float64, 'wheels/left/voltage', 10)
        self.right_wheel_pub = self.create_publisher(Float64, 'wheels/right/voltage', 10)

        # create subscribers
        self.wheels_sub = self.create_subscription(
            JointState,
            'wheels/state',
            self.wheels_state_callback,
            10)
        self.imu_sub = self.create_subscription(
            Imu,
            'bno055/imu',
            self.imu_callback,
            10)
        
        self.wheels_sub  # prevent unused variable warning
        self.imu_sub

        # others
        self.timer_period = 0.01  # seconds

        # control variables
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.i = 0.0
        self.it = 250
        self.dir = True
        self.euler = [0.0]*3
        self.d_euler = [0.0]*3
        self.wheels_pos = [0.0]*2
        self.wheels_pos_init = [0.0]*2
        self.wheels_first = True

        self.x_ref = np.array([0.0]*7)
        # self.K = np.array([
        #                 [-0.0614, -19.4418, -189.5513, -13.4797, -32.9301, -1.8999, -26.1478],
        #                 [-0.0614, -19.4418, -189.5513, -13.4797, -32.9301,  1.8999,  26.1478]
        #                 ])
        # self.K = np.array([
        #                 [-0.0557,  -17.6488, -132.9193,  -13.6340,  -23.5182,   -1.0623,  -11.2285],
        #                 [-0.0557,  -17.6488, -132.9193,  -13.6340,  -23.5182,    1.0623,   11.2285]
        #                 ])
        # self.K = np.array([
        #                 [-0.0635,   -6.4100,  -80.9795,   -7.8829,  -13.4070,   -1.0623,  -11.2285],
        #                 [-0.0635,   -6.4100,  -80.9795,   -7.8829,  -13.4070,    1.0623,   11.2285]
        #                 ])
        # self.K = np.array([
        #                 [-0.0045,   -0.089,  -8.67,   -0.72,  -1.33,   -0.007,  -0.08],
        #                 [-0.0045,   -0.089,  -8.67,   -0.72,  -1.33,    0.007,   0.08]
        #                 ]) 
        self.K = np.array([
                        [-0.0007,   -0.055,  -50.92,   -4.49,  -7.49,   -0.0007,  -0.08],
                        [-0.0007,   -0.055,  -50.92,   -4.49,  -7.49,    0.0007,   0.08]
                        ]) 
        self.u = np.array([0, 0])

        self.i_theta = 0.0
        self.theta = 0.0 # average angle of wheels
        self.d_theta = 0.0
        self.psi = 0.0 # pitch
        self.d_psi = 0.0
        self.phi = 0.0 # phi
        self.d_phi = 0.0 # yaw
        self.x = np.array([0.0]*7)

        self.pre_theta = 0.0

        self.wheel_cur = [0.0, 0.0]
        self.wheel_pre = [0.0, 0.0]
        self.wheel_real = [0.0, 0.0]
        self.wheel_tmp = [0.0, 0.0]

        self.pre_u = 0.0#np.array([0, 0])
        self.u_ = np.array([0, 0])
        self.first_phi = 0.0
        self.first = True

        self.wheels_ready = False
        self.imu_ready = False

        self.pre_e = 0
        self.d_e = 0
        self.i_e = 0

        time.sleep(0.3)

    def wheels_state_callback(self, msg : JointState):
        # print(f"{msg.position[LEFT]} {msg.position[RIGHT]}")
        if self.wheels_first is True:
            self.wheels_pos_init = msg.position
            self.wheels_first = False
        self.wheels_pos[LEFT] = msg.position[LEFT] - self.wheels_pos_init[LEFT]
        self.wheels_pos[RIGHT] = msg.position[RIGHT] - self.wheels_pos_init[RIGHT]

        self.wheels_ready = True

    def imu_callback(self, msg : Imu):
        # print(f"{msg.orientation.x} {msg.orientation.y} {msg.orientation.z} {msg.orientation.w}")
        quat_df = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]
        if quat_df[3] != 0:
            quat = Quaternion(quat_df)
            rot = Rotation.from_quat(quat)
            self.euler = rot.as_euler('xyz', degrees=False)
            self.imu_ready = True
        
        self.d_euler = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        # print(self.rot_euler)

    def timer_callback(self):

        if (self.imu_ready is True) and (self.wheels_ready is True):
            self.get_states()
            self.control_step()


            left_wheel_msg = Float64()
            right_wheel_msg = Float64()

            left_wheel_msg.data = float(np.clip(self.u, -5, 5))#0.0#
            right_wheel_msg.data = float(np.clip(self.u, -5, 5))#0.0#
            
            self.left_wheel_pub.publish(left_wheel_msg)
            self.right_wheel_pub.publish(right_wheel_msg)
            # self.get_logger().info('Publishing: "%f"' % self.dir)
            # print(f"{self.dir} {self.i}")


    def control_step(self):
        Kp = 10.0
        Ki = 0.0
        Kd = 0.0

        psi_ref = 0.02

        # psi_offset = 0.024
        

        self.e = psi_ref - self.x[PSI]
        if self.first is True:
            self.first = False
            self.pre_e = self.e
        self.d_e = (self.e - self.pre_e)/self.timer_period
        self.i_e += (self.e * self.timer_period)


        self.u_ = -(Kp * self.e + Kd * self.d_e + Ki * self.i_e)

        d_u = self.u_ - self.pre_u
        self.u = (self.u_ - 0.85*d_u)
        self.pre_u = self.u
        # self.u[RIGHT] = Kp * self.e

        self.pre_e = self.e

        print(f"psi: {self.x[PSI]:.3f}  u: {self.u:.3f} e: {self.e:.3f}  i_e: {self.i_e:.3f}  d_e: {self.d_e:.3f}")
        # --------------------------------
        # self.e = self.x_ref - self.x
        # self.u = np.dot(self.K, self.e)
        # --------------------------------
        # print(self.e)

        # d_u = self.u_ - self.pre_u
        # self.u = (self.u_ - 0.85*d_u)
        # self.pre_u = self.u
        
        # print(self.u)

    def get_states(self):

        # get wheel angles

        for i in range(2):
            self.wheel_tmp[i] = ((2*np.pi + self.wheels_pos[i] - self.wheel_pre[i]) % (2*np.pi))
            if self.wheel_tmp[i] > np.pi:
                self.wheel_cur[i] += (self.wheel_tmp[i] - 2*np.pi)
            else:
                self.wheel_cur[i] += self.wheel_tmp[i]
            
            self.wheel_pre[i] = self.wheels_pos[i]

        # print(f"Left: {self.wheel_cur[LEFT]}; Righayt: {self.wheel_cur[RIGHT]}")

        # get state variables
        

        self.theta = 0.5*(-self.wheel_cur[LEFT] + self.wheel_cur[RIGHT])# + self.euler[PITCH]
        self.i_theta += (self.theta * self.timer_period)

        if self.first is True:
            self.pre_theta = self.theta
            self.first_phi = self.euler[YAW]
            print(self.first_phi)
            self.first = False
            print("HOI")

        self.d_theta = (self.pre_theta - self.theta)#/self.timer_period
        self.psi = self.euler[PITCH]
        self.d_psi = self.d_euler[PITCH]
        self.phi = self.euler[YAW] - self.first_phi
        self.d_phi = self.d_euler[YAW]

        self.x[I_THETA] = self.i_theta
        self.x[THETA] = self.theta
        self.x[PSI] = self.psi
        self.x[D_THETA] = self.d_theta
        self.x[D_PSI] = self.d_psi
        self.x[PHI] = self.phi
        self.x[D_PHI] = self.d_phi

        self.pre_theta = self.theta

        # print(f"enc_l: {self.wheel_cur[LEFT]}    enc_r: {-self.wheel_cur[RIGHT]}")
        # print(f"Theta: {self.theta:.3f}; I_Theta: {self.i_theta:.3f}; D_Theta: {self.d_theta:.3f}; Psi: {self.psi:.3f}; D_Psi: {self.d_psi:.3f}; Phi: {self.phi:.3f}; D_Phi: {self.d_phi:.3f};")
        

def main(args=None):
    rclpy.init(args=args)

    minimal_publisher = MinimalPublisher()

    rclpy.spin(minimal_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()