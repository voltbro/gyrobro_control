import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState, Imu

from scipy.spatial.transform import Rotation
import scipy.signal
from std_srvs.srv import SetBool
from geometry_msgs.msg import Twist
# from gyrobro.gyrobro.

import numpy as np

import time
from collections import deque


class LiveFilter:
    def __init__(self, b, a):
        """Initialize live filter based on difference equation.

        Args:
            b (array-like): numerator coefficients obtained from scipy.
            a (array-like): denominator coefficients obtained from scipy.
        """
        self.b = b
        self.a = a
        self._xs = deque([0] * len(b), maxlen=len(b))
        self._ys = deque([0] * (len(a) - 1), maxlen=len(a)-1)
    def process(self, x):
        """Filter incoming data with standard difference equations.
        """
        self._xs.appendleft(x)
        y = np.dot(self.b, self._xs) - np.dot(self.a[1:], self._ys)
        y = y / self.a[0]
        self._ys.appendleft(y)

        return y

    def __call__(self, x):
        return self.process(x)

    def _process(self, x):
        raise NotImplementedError("Derived class must implement _process")



class PID_Balance(Node):

    def __init__(self):
        super().__init__('pid_balance')

        self.declare_parameter('freq', 100.0)
        self.declare_parameter('wheels_left_cmd_topic', "wheels/left/torque")
        self.declare_parameter('wheels_right_cmd_topic', "wheels/right/torque")
        self.declare_parameter('wheels_state_topic', "wheels/state")
        self.declare_parameter('imu_topic', "bno055/imu")
        self.declare_parameter('cmd_vel_topic', "cmd_vel_gyrobro")
        self.declare_parameter('torq_max', 20.0)
        self.declare_parameter('Kt', 1.0)
        self.declare_parameter('Kp', 1.0)
        self.declare_parameter('Ki', 0.0)
        self.declare_parameter('Kd', 0.0)
        self.declare_parameter('Kp_vel', 0.0)
        self.declare_parameter('Ki_vel', 0.0)
        self.declare_parameter('Kd_vel', 0.0)
        self.declare_parameter('pitch_offset', 0.0)

        freq = self.get_parameter('freq').get_parameter_value().double_value
        wheels_left_cmd_topic = self.get_parameter('wheels_left_cmd_topic').get_parameter_value().string_value
        wheels_right_cmd_topic = self.get_parameter('wheels_right_cmd_topic').get_parameter_value().string_value
        wheels_state_topic = self.get_parameter('wheels_state_topic').get_parameter_value().string_value
        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        vel_cmd_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self.torq_max = self.get_parameter('torq_max').get_parameter_value().double_value
        self.Kt = self.get_parameter('Kt').get_parameter_value().double_value
        self.check_parameters()
        self.get_logger().info('Kp: "%s"' % self.Kp)
        self.get_logger().info('Ki: "%s"' % self.Ki)
        self.get_logger().info('Kd: "%s"' % self.Kd)

        self.mode_srv = self.create_service(SetBool, 'gyrobro_mode', self.mode_srv_callback)

        self.Ts = 1.0/freq

        self.wheel_left_cmd_pub = self.create_publisher(Float64, wheels_left_cmd_topic, 1)
        self.wheel_right_cmd_pub = self.create_publisher(Float64, wheels_right_cmd_topic, 1)

        self.wheel_left_cmd_sub = self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            1)
        
        self.vel_cmd_sub = self.create_subscription(
            Twist,
            vel_cmd_topic,
            self.vel_cmd_callback,
            1
        )
        wheels_state_topic = "wheels/state"
        self.wheels_state_sub = self.create_subscription(
            JointState,
            wheels_state_topic,
            self.wheels_state_callback,
            1)
        
        self.left_torq_msg = Float64()
        self.right_torq_msg = Float64()



        timer_period = self.Ts
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        self.pitch = 0.0
        self.yaw = 0.0
        self.d_pitch = 0.0
        self.d_yaw = 0.0
        self.theta_l = 0.0
        self.theta_r = 0.0

        self.psi = 0.0
        self.phi = 0.0
        self.pre_phi = 0.0
        self.theta = 0.0
        self.i_theta = 0.0
        self.d_theta = 0.0
        self.d_theta_iir = 0.0
        self.pre_theta = 0.0

        self.ref_d_theta = 0.0
        self.ref_theta = 0.0
        self.ref_i_theta = 0.0
        self.ref_d_psi = 0.0
        self.ref_psi = 0.0
        self.ref_d_phi = 0.0
        self.ref_phi = 0.0
        self.ref_vel = 0.0

        self.pre_theta_l = 0.0
        self.pre_theta_r = 0.0
        self.wheel_angle = [0.0]*2
        self.wheel_speed = [0.0]*2
        self.first_wheel_angle = [0.0]*2
        self.first_phi = 0.0
        self.first_wheel_msg = True
        self.first_imu_msg = True

        self.e = 0.0
        self.d_e = 0.0
        self.i_e = 0.0
        self.pre_e = 0.0

        self.e_vel = 0.0
        self.d_e_vel = 0.0
        self.i_e_vel = 0.0
        self.pre_e_vel = 0.0
        # self.Kp_vel = 0.3
        # self.Ki_vel = 0.0000
        # self.Kd_vel = 0.0001

        self.u = 0.0
        self.ang_u = 0.0

        self.mode = 0

        self.elapsed_lst = []
        self.it = 0
        self.cur_time = 0.0
        self.prev_time = 0.0

        iir_b, iir_a = scipy.signal.iirfilter(4, Wn=1.5, fs=freq, btype="low", ftype="butter")
        self.live_filter = LiveFilter(iir_b, iir_a)
        iir_b, iir_a = scipy.signal.iirfilter(4, Wn=5.0, fs=freq, btype="low", ftype="butter")
        self.live_filter_vel = LiveFilter(iir_b, iir_a)

    def check_parameters(self):
        
        self.Kp = self.get_parameter('Kp').get_parameter_value().double_value
        self.Ki = self.get_parameter('Ki').get_parameter_value().double_value
        self.Kd = self.get_parameter('Kd').get_parameter_value().double_value

        self.Kp_vel = self.get_parameter('Kp_vel').get_parameter_value().double_value
        self.Ki_vel = self.get_parameter('Ki_vel').get_parameter_value().double_value
        self.Kd_vel = self.get_parameter('Kd_vel').get_parameter_value().double_value

        self.pitch_offset = self.get_parameter('pitch_offset').get_parameter_value().double_value


    def vel_cmd_callback(self, msg : Twist):
        # self.ref_pitch = (msg.linear.x)/50# - 0.0025
        # self.get_logger().info('Ref_Pitch: "%s"' % self.ref_pitch)
        self.ref_vel = self.live_filter_vel((msg.linear.x))
        self.ref_d_phi = msg.angular.z*2
        # self.get_logger().info(f"ref_d_theta: {self.ref_d_theta:.2f}")


    def wheels_state_callback(self, msg : JointState):
        if self.first_wheel_msg is True:
             self.first_wheel_angle[0] = msg.position[0]
             self.first_wheel_angle[1] = msg.position[1]
             self.first_wheel_msg = False
        self.wheel_angle[0] = (msg.position[0] - self.first_wheel_angle[0])
        self.wheel_angle[1] = -(msg.position[1] - self.first_wheel_angle[1])
        self.wheel_speed[0] = msg.velocity[0]
        self.wheel_speed[1] = -msg.velocity[1]


    def mode_srv_callback(self, request, response):
        if request.data is True:
            self.mode = True
            self.get_logger().info("Incoming request to start balance control")
        else:
            self.mode = False
            self.get_logger().info("Incoming request to stop balance control")
        response.success = True
        

        return response

    def imu_callback(self, msg : Imu):
        rot = Rotation.from_quat([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
        rot_euler = rot.as_euler('xyz', degrees=False)

        # self.get_logger().info(f"psi: {rot_euler[1]:.2f} | d_psi: {msg.angular_velocity.y:.2f} | phi: {rot_euler[2]:.2f} | d_phi: {msg.angular_velocity.z:.2f}")

        if self.first_imu_msg is True:
            self.first_imu_msg = False
            self.first_phi = rot_euler[2]

        self.pitch = rot_euler[1]
        self.yaw = rot_euler[2] - self.first_phi

        self.d_pitch = msg.angular_velocity.y
        self.d_yaw = msg.angular_velocity.z

    def get_states(self, dt):
        # get sensor states
        phi_tmp = ((2*np.pi - self.yaw - self.pre_phi) % (2*np.pi))
        if phi_tmp > np.pi:
            self.phi += (phi_tmp - 2*np.pi)
        else:
            self.phi += phi_tmp
        self.pre_phi = self.phi

        self.psi = -self.pitch - self.pitch_offset
        self.d_psi = -self.d_pitch
        self.d_phi = -self.d_yaw

        theta_l_tmp = ((2*np.pi + self.wheel_angle[0] - self.pre_theta_l) % (2*np.pi))
        if theta_l_tmp > np.pi:
                self.theta_l += (theta_l_tmp - 2*np.pi)
        else:
                self.theta_l += theta_l_tmp
        self.pre_theta_l = self.theta_l

        theta_r_tmp = ((2*np.pi + self.wheel_angle[1] - self.pre_theta_r) % (2*np.pi))
        if theta_r_tmp > np.pi:
            self.theta_r += (theta_r_tmp - 2*np.pi)
        else:
            self.theta_r += theta_r_tmp
        self.pre_theta_r = self.theta_r

        self.theta = 0.5 * (self.theta_l + self.theta_r)# - self.psi
        self.i_theta += (self.theta*dt)#self.Ts)
        # self.d_theta = (self.theta - self.pre_theta) / dt#self.Ts
        self.d_theta = 0.5 * (self.wheel_speed[0] + self.wheel_speed[1])
        self.d_theta_iir = self.live_filter(self.d_theta)
        self.pre_theta = self.theta
        
        # x = np.array([[self.i_theta],
        #               [self.theta],
        #               [self.psi],
        #               [self.d_theta],
        #               [self.d_psi],
        #               [self.phi],
        #               [self.d_phi]], dtype=float)
        # return x

    def timer_callback(self):

        self.cur_time = time.time()
        dt = (self.prev_time - self.cur_time)*(-1)
        self.prev_time = self.cur_time

        
        self.get_states(dt)
        
        # PID
        if self.mode is True and np.abs(self.pitch) < 0.77:
            
            # --------------------------------------------

            self.e_vel = self.ref_vel - self.d_theta_iir
            self.d_e_vel = (self.e_vel - self.pre_e_vel)/dt#self.Ts
            self.i_e_vel += (self.e_vel * dt)#self.Ts)
            self.i_e_vel = np.clip(self.i_e_vel, -5.0, 5.0)
            self.pre_e_vel = self.e_vel

            self.ref_psi = -(self.Kp_vel * self.e_vel + self.Kd_vel * self.d_e_vel  + self.Ki_vel * self.i_e_vel)

            # --------------------------------------------
            self.e = self.ref_psi - self.psi
            # self.d_e = (self.e - self.pre_e)/dt#self.Ts
            self.d_e = - self.d_psi
            self.i_e += (self.e * dt)#self.Ts)
            self.i_e = np.clip(self.i_e, -5.0, 5.0)
            self.pre_e = self.e

            self.ang_u = 0.9 * (self.ref_d_phi - self.d_phi)

            self.u = self.Kp * self.e + self.Ki * self.i_e + self.Kd * self.d_e# + 0.4 * (self.ref_vel - self.d_theta)

            # convert torq to current
            # self.u *= 2.7#0.37#2.7#self.Kt
            
            self.u = np.clip(self.u, -self.torq_max, self.torq_max)
            # self.u = np.clip(self.u, -3.0, 3.0)
            # max(min(self.u, 2.0), -2.0)
            self.left_torq_msg.data = self.u + self.ang_u
            self.right_torq_msg.data = -self.u + self.ang_u
            
            
        else:
            self.u = 0.0
            self.ang_u = 0.0
            self.i_e = 0.0

            self.left_torq_msg.data = self.u
            self.right_torq_msg.data = -self.u

        # self.get_logger().info(f"real: {self.d_theta:.2f} | filtered: {self.d_theta_iir:.2f}")# | d_psi: {self.d_phi:.2f} | ref_d_psi: {self.ref_d_phi:.2f}")

        self.wheel_left_cmd_pub.publish(self.left_torq_msg)
        self.wheel_right_cmd_pub.publish(self.right_torq_msg)

        self.check_parameters()

        # end_time = time.time()
        # elapsed = (end_time - start_time) * 1000
        self.elapsed_lst.append(dt)

        if self.it % 100 == 0:
            mean_elapsed = np.mean(np.array(self.elapsed_lst, dtype=float))
            self.get_logger().info(f"dt: {mean_elapsed:.3f} | ref_psi: {self.ref_psi:.3f} | psi: {self.psi:.3f}")
            self.elapsed_lst = []
        self.it += 1

        # self.get_logger().info(f"ref_psi: {self.ref_pitch:.2f} | psi: {self.pitch:.2f} | u: {self.u:.2f}")


def main(args=None):
    rclpy.init(args=args)

    pid_balance = PID_Balance()

    rclpy.spin(pid_balance)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    pid_balance.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()