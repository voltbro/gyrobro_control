def main():
    print('Hi from mpc_balance.')


if __name__ == '__main__':
    main()
import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from scipy.spatial.transform import Rotation
import numpy as np
import control
import time

from mpc_balance.dynamics import BalancingRobotDynamics
from mpc_balance.LinearKalmanFilter import LinearKalmanFilter
from mpc_balance.ExtendedKalmanFilter import ExtendedKalmanFilter
from mpc_balance.UnscentedKalmanFilter import UnscentedKalmanFilter

from pyMPC.mpc import MPCController

class MPC_Balance(Node):

    def __init__(self):
        super().__init__('pid_balance')

        # read config
        # system
        self.declare_parameter('freq', 100.0)
        self.declare_parameter('wheels_left_cmd_topic', "wheels/left/torque")
        self.declare_parameter('wheels_right_cmd_topic', "wheels/right/torque")
        self.declare_parameter('wheels_state_topic', "wheels/state")
        self.declare_parameter('imu_topic', "bno055/imu")
        
        self.declare_parameter('state_estimation', "lkf")
        # robot
        self.declare_parameter('g', 9.81)
        self.declare_parameter('m', 0.0975)
        self.declare_parameter('hw', 0.045)
        self.declare_parameter('R', 0.159)
        self.declare_parameter('M', 4.346)
        self.declare_parameter('W', 0.37)
        self.declare_parameter('D', 0.09)
        self.declare_parameter('h', 0.4)
        self.declare_parameter('fm', 0.0022)
        self.declare_parameter('fw', 0.0063)
        self.declare_parameter('Mstator', 0.548)
        self.declare_parameter('R_stator', 0.105)
        self.declare_parameter('hw_stator', 0.025)
        self.declare_parameter('Jm', 0.00001)
        self.declare_parameter('n', 1.0)
        self.declare_parameter('torq_max', 20.0)
        self.declare_parameter('Kt', 1.0)
        # lkf
        self.declare_parameter('x0_lkf', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('P0_lkf', [0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        self.declare_parameter('sigma_lkf', [2.0, 2.0, 0.05, 0.1, 0.02])
        self.declare_parameter('Q_lkf', [0.000000003, 0.001, 1.0, 1000.0, 100.0, 0.0001, 1.0])
        # ekf
        self.declare_parameter('x0_ekf', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('P0_ekf', [0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        self.declare_parameter('sigma_ekf', [2.0, 2.0, 0.05, 0.1, 0.02])
        self.declare_parameter('Q_ekf', [0.000000003, 0.001, 1.0, 1000.0, 100.0, 0.0001, 1.0])
        # ukf
        self.declare_parameter('x0_ukf', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('P0_ukf', [0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        self.declare_parameter('sigma_ukf', [2.0, 0.1, 0.05, 0.1, 0.02])
        self.declare_parameter('Q_ukf', [0.000000003, 0.001, 1.0, 1000.0, 100.0, 0.0004, 1.0])
        self.declare_parameter('kappa_ukf', 0.0)
        self.declare_parameter('alpha_ukf', 0.1)
        self.declare_parameter('beta_ukf', 2.0)
        
        # mpc
        self.declare_parameter('n_horizon_mpc', 60)
        self.declare_parameter('max_torq_mpc', 5.0)
        self.declare_parameter('max_d_torq_mpc', 0.0)
        self.declare_parameter('max_psi_mpc', 0.3)
        self.declare_parameter('Q_mpc', [0.0, 40.0, 5000.0, 16.0, 100.0, 500.0, 50.0])
        self.declare_parameter('R_du_mpc', 20000.0)
        self.declare_parameter('R_u_mpc', 0.0)
        self.declare_parameter('x0_mpc', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        # system
        freq = self.get_parameter('freq').get_parameter_value().double_value
        wheels_left_cmd_topic = self.get_parameter('wheels_left_cmd_topic').get_parameter_value().string_value
        wheels_right_cmd_topic = self.get_parameter('wheels_right_cmd_topic').get_parameter_value().string_value
        wheels_state_topic = self.get_parameter('wheels_state_topic').get_parameter_value().string_value
        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.state_estimation_type = self.get_parameter('state_estimation').get_parameter_value().string_value
        cmd_vel_topic = "cmd_vel"
        # robot
        self.g = self.get_parameter('g').get_parameter_value().double_value
        self.m = self.get_parameter('m').get_parameter_value().double_value
        self.hw = self.get_parameter('hw').get_parameter_value().double_value
        self.R = self.get_parameter('R').get_parameter_value().double_value
        self.M = self.get_parameter('M').get_parameter_value().double_value
        self.W = self.get_parameter('W').get_parameter_value().double_value
        self.D = self.get_parameter('D').get_parameter_value().double_value
        self.h = self.get_parameter('h').get_parameter_value().double_value
        self.fm = self.get_parameter('fm').get_parameter_value().double_value
        self.fw = self.get_parameter('fw').get_parameter_value().double_value
        self.Mstator = self.get_parameter('Mstator').get_parameter_value().double_value
        self.R_stator = self.get_parameter('R_stator').get_parameter_value().double_value
        self.hw_stator = self.get_parameter('hw_stator').get_parameter_value().double_value
        self.Jm = self.get_parameter('Jm').get_parameter_value().double_value
        self.n = self.get_parameter('n').get_parameter_value().double_value
        self.torq_max = self.get_parameter('torq_max').get_parameter_value().double_value
        self.Kt = self.get_parameter('Kt').get_parameter_value().double_value
        # mpc
        self.Q_mpc = self.get_parameter('Q_mpc').get_parameter_value().double_array_value
        self.R_du_mpc = self.get_parameter('R_du_mpc').get_parameter_value().double_value
        self.R_u_mpc = self.get_parameter('R_u_mpc').get_parameter_value().double_value
        self.max_psi_mpc = self.get_parameter('max_psi_mpc').get_parameter_value().double_value
        self.max_d_torq_mpc = self.get_parameter('max_d_torq_mpc').get_parameter_value().double_value
        self.max_torq_mpc = self.get_parameter('max_torq_mpc').get_parameter_value().double_value
        self.n_horizon_mpc = self.get_parameter('n_horizon_mpc').get_parameter_value().integer_value
        self.x0_mpc = self.get_parameter('x0_mpc').get_parameter_value().double_array_value
        if self.max_d_torq_mpc == 0.0:
            self.max_d_torq_mpc = np.inf
        # lkf
        self.x0_lkf = self.get_parameter('x0_lkf').get_parameter_value().double_array_value
        self.P0_lkf = self.get_parameter('P0_lkf').get_parameter_value().double_array_value
        self.sigma_lkf = self.get_parameter('sigma_lkf').get_parameter_value().double_array_value
        self.Q_lkf = self.get_parameter('Q_lkf').get_parameter_value().double_array_value
        # ekf
        self.x0_ekf = self.get_parameter('x0_ekf').get_parameter_value().double_array_value
        self.P0_ekf = self.get_parameter('P0_ekf').get_parameter_value().double_array_value
        self.sigma_ekf = self.get_parameter('sigma_ekf').get_parameter_value().double_array_value
        self.Q_ekf = self.get_parameter('Q_ekf').get_parameter_value().double_array_value
        # ukf
        self.x0_ukf = self.get_parameter('x0_ukf').get_parameter_value().double_array_value
        self.P0_ukf = self.get_parameter('P0_ukf').get_parameter_value().double_array_value
        self.sigma_ukf = self.get_parameter('sigma_ukf').get_parameter_value().double_array_value
        self.Q_ukf = self.get_parameter('Q_ukf').get_parameter_value().double_array_value
        self.kappa_ukf = self.get_parameter('kappa_ukf').get_parameter_value().double_value
        self.alpha_ukf = self.get_parameter('alpha_ukf').get_parameter_value().double_value
        self.beta_ukf = self.get_parameter('beta_ukf').get_parameter_value().double_value


        # ROS stuff
        self.Ts = 1.0/freq

        self.mode_srv = self.create_service(SetBool, 'gyrobro_mode', self.mode_srv_callback)

        self.wheel_left_cmd_pub = self.create_publisher(Float64, wheels_left_cmd_topic, 10)
        self.wheel_right_cmd_pub = self.create_publisher(Float64, wheels_right_cmd_topic, 10)

        self.imu_sub = self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            10)
        
        self.wheels_state_sub = self.create_subscription(
            JointState,
            wheels_state_topic,
            self.wheels_state_callback,
            10)
        
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            cmd_vel_topic,
            self.cmd_vel_callback,
            10
        )

        timer_period = self.Ts
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.mode = 0
        
        # control stuff
        dim_x = len(self.x0_lkf)
        dim_u = 2
        dim_y = 5

        dyn = BalancingRobotDynamics(self.Ts)
        dyn.set_physical_params(
                            g = self.g,
                            m = self.m,
                            hw = self.hw,
                            R = self.R,
                            M = self.M,
                            W =self.W,
                            D = self.D,
                            h = self.h,
                            fm = self.fm,
                            fw = self.fw,
                            Jm = self.Jm,
                            Kt = self.Kt,
                            n = self.n,
                            Mstator = self.Mstator,
                            R_stator = self.R_stator,
                            hw_stator = self.hw_stator
                            )
        self.A, self.B = dyn.linear_dynamics()

        self.Q_mpc = np.diag(self.Q_mpc)
        self.R_du_mpc = np.diag([self.R_du_mpc, self.R_du_mpc])
        self.R_u_mpc = np.diag([self.R_u_mpc, self.R_u_mpc])
        self.ref_x = np.zeros((dim_x,), dtype=float)
        uminus1 = np.zeros((dim_u,), dtype=float)
        max_u = np.array([self.max_torq_mpc, self.max_torq_mpc])
        max_x = np.array([np.inf, np.inf, self.max_psi_mpc, np.inf, np.inf, np.inf, np.inf])
        max_du = np.array([self.max_d_torq_mpc]*2)
        self.x0_mpc = np.array(self.x0_mpc, dtype=float)

        # self.get_logger().info('"%s"' % self.B)

        self.mpc = MPCController(self.A, self.B,
                  Np=self.n_horizon_mpc, 
                  x0=self.x0_mpc,
                  xref=self.ref_x,
                  uminus1=uminus1,
                  
                  Qx=self.Q_mpc, 
                  QxN=self.Q_mpc, 
                  Qu=self.R_u_mpc,
                  QDu=self.R_du_mpc,

                  xmin=-max_x,
                  xmax=max_x,
                  umin=-max_u,
                  umax=max_u,
                  Dumin=-max_du,
                  Dumax=max_du)
        self.mpc.setup()
        self.u = uminus1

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
        self.pre_theta = 0.0

        self.ref_d_theta = 0.0
        self.ref_theta = 0.0
        self.ref_i_theta = 0.0
        self.ref_d_psi = 0.0
        self.ref_psi = 0.0
        self.ref_d_phi = 0.0
        self.ref_phi = 0.0
        # self.u = np.zeros((2,1))  

        # Filters
        
        # LKF
        H_lkf = np.array([[0, 1, 0, 0, 0, 0, 0],
                        [0, 0, 1, 0, 0, 0, 0],
                        [0, 0, 0, 0, 1, 0, 0],
                        [0, 0, 0, 0, 0, 1, 0],
                        [0, 0, 0, 0, 0, 0, 1]])
        Q_lkf = np.diag(self.Q_lkf)
        Q_lkf[0][1] = self.Ts**3/2
        Q_lkf[0][3] = self.Ts**2/2
        Q_lkf[1][0] = self.Ts**3/2
        Q_lkf[1][3] = self.Ts
        Q_lkf[2][4] = self.Ts
        Q_lkf[3][0] = self.Ts**2/2
        Q_lkf[3][1] = self.Ts
        Q_lkf[4][2] = self.Ts
        Q_lkf[5][6] = self.Ts
        Q_lkf[6][5] = self.Ts
        R_lkf = np.diag(self.sigma_lkf)
        self.x0_lkf = np.array(self.x0_lkf, dtype=float).reshape((dim_x, 1))
        self.P0_lkf = np.diag(self.P0_lkf)

        self.lkf = LinearKalmanFilter(dim_x, dim_u, dim_y)
        self.lkf.set_dynamics(self.A, self.B)
        self.lkf.set_initial_estimate(self.x0_lkf, self.P0_lkf)
        self.lkf.set_measurement_matrix(H_lkf)
        self.lkf.set_noise(R_lkf, Q_lkf)
        
        # EKF
        H_ekf = np.array([[0, 1, 0, 0, 0, 0, 0],
                        [0, 0, 1, 0, 0, 0, 0],
                        [0, 0, 0, 0, 1, 0, 0],
                        [0, 0, 0, 0, 0, 1, 0],
                        [0, 0, 0, 0, 0, 0, 1]])
        Q_ekf = np.diag(self.Q_ekf)
        Q_ekf[0][1] = self.Ts**3/2
        Q_ekf[0][3] = self.Ts**2/2
        Q_ekf[1][0] = self.Ts**3/2
        Q_ekf[1][3] = self.Ts
        Q_ekf[2][4] = self.Ts
        Q_ekf[3][0] = self.Ts**2/2
        Q_ekf[3][1] = self.Ts
        Q_ekf[4][2] = self.Ts
        Q_ekf[5][6] = self.Ts
        Q_ekf[6][5] = self.Ts
        R_ekf = np.diag(self.sigma_ekf)

        self.x0_ekf = np.array(self.x0_ekf, dtype=float).reshape((dim_x, 1))
        self.P0_ekf = np.diag(self.P0_ekf)
        # self.get_logger().info('"%s"' % self.x0_ekf)
        self.ekf = ExtendedKalmanFilter(dim_x, dim_u, dim_y)
        self.ekf.set_dynamics(dyn.nonlinear_dynamics)
        self.ekf.set_initial_estimate(self.x0_ekf, self.P0_ekf)
        self.ekf.set_measurement_matrix(H_ekf)
        self.ekf.set_noise(R_ekf, Q_ekf)

        # UKF
        H_ukf = np.array([[0, 1, 0, 0, 0, 0, 0],
                        [0, 0, 1, 0, 0, 0, 0],
                        [0, 0, 0, 0, 1, 0, 0],
                        [0, 0, 0, 0, 0, 1, 0],
                        [0, 0, 0, 0, 0, 0, 1]])
        Q_ukf = np.diag(self.Q_ekf)
        Q_ukf[0][1] = self.Ts**3/2
        Q_ukf[0][3] = self.Ts**2/2
        Q_ukf[1][0] = self.Ts**3/2
        Q_ukf[1][3] = self.Ts
        Q_ukf[2][4] = self.Ts
        Q_ukf[3][0] = self.Ts**2/2
        Q_ukf[3][1] = self.Ts
        Q_ukf[4][2] = self.Ts
        Q_ukf[5][6] = self.Ts
        Q_ukf[6][5] = self.Ts
        R_ukf = np.diag(self.sigma_ukf)
        self.x0_ukf = np.array(self.x0_ukf, dtype=float).reshape((dim_x, 1))
        self.P0_ukf = np.diag(self.P0_ukf)
        self.ukf = UnscentedKalmanFilter(dim_x, 
                            dim_u, 
                            dim_y,
                            float(self.kappa_ukf),
                            float(self.alpha_ukf),
                            float(self.beta_ukf)
                            )
        self.ukf.set_dynamics(dyn.nonlinear_dynamics)
        self.ukf.set_initial_estimate(self.x0_ukf, self.P0_ukf)
        self.ukf.set_measurement_matrix(H_ukf)
        self.ukf.set_noise(R_ukf, Q_ukf)

        self.it = 0
        self.elapsed_time_vector = []

    def mode_srv_callback(self, request, response):
        if request.data == True:
            self.mode = 1
            response.message = "Control: On"
            self.get_logger().info("Incoming request to start balance control")
        else:
            self.mode = 0
            response.message = "Control: Off"
            self.get_logger().info("Incoming request to stop balance control")
        
        response.success = True
        
        return response
    
    def cmd_vel_callback(self, msg : Twist):
        self.ref_d_theta = msg.linear.x
        self.ref_d_phi = msg.angular.z

    def imu_callback(self, msg : Imu):
        rot = Rotation.from_quat([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
        rot_euler = rot.as_euler('xyz', degrees=False)

        self.pitch = rot_euler[1]
        self.yaw = rot_euler[2]

        self.d_pitch = msg.angular_velocity.y
        self.d_yaw = msg.angular_velocity.z


    def wheels_state_callback(self, msg : JointState):
        self.theta_l = -msg.position[0]
        self.theta_r = msg.position[1]


    def get_states(self):
        # get sensor states
        phi_tmp = ((2*np.pi - self.yaw - self.pre_phi) % (2*np.pi))
        if phi_tmp > np.pi:
                self.phi += (phi_tmp - 2*np.pi)
        else:
                self.phi += phi_tmp
        self.pre_phi = self.phi

        self.psi = -self.pitch
        self.d_psi = -self.d_pitch
        self.d_phi = -self.d_yaw

        self.theta = 0.5 * (self.theta_l + self.theta_r) + self.psi
        self.i_theta += (self.theta*self.Ts)
        self.d_theta = (self.theta - self.pre_theta) / self.Ts
        self.pre_theta = self.theta
        
        x = np.array([[self.i_theta],
                      [self.theta],
                      [self.psi],
                      [self.d_theta],
                      [self.d_psi],
                      [self.phi],
                      [self.d_phi]], dtype=float)
        return x
        
    def timer_callback(self):
        left_torq_msg = Float64()
        right_torq_msg = Float64()
        
        # -----------------------------------
        # Insert you controller here
        if self.mode == True:
            # get states
            x = self.get_states()

            z = np.array([  [self.theta],
                            [self.psi],
                            [self.d_psi],
                            [self.phi],
                            [self.d_phi]], dtype=float)
            
            # State Estimation
            # self.get_logger().info('"%s"' % self.state_estimation_type )
            
            if self.state_estimation_type == "lkf":
                self.lkf.predict([[ self.u[0]], 
                                [-self.u[1]]])
                x = self.lkf.update(z)
            elif self.state_estimation_type == "ekf":
                self.ekf.predict([[ self.u[0]], 
                                [-self.u[1]]])
                x = self.ekf.update(z)
            elif self.state_estimation_type == "ukf":
                self.ukf.predict([[ self.u[0]], 
                                [-self.u[1]]])
                x = self.ukf.update(z)



            # form reference vector
            self.ref_theta += (self.ref_d_theta*self.Ts)
            self.ref_i_theta += (self.ref_theta*self.Ts)
            self.ref_d_psi = 0
            self.ref_psi = 0
            self.ref_phi += (self.ref_d_phi*self.Ts)
            self.ref_x = np.array([self.ref_i_theta,
                            self.ref_theta,
                            self.ref_psi,
                            self.ref_d_theta,
                            self.ref_d_psi,
                            self.ref_phi,
                            self.ref_d_phi], dtype=float)
                      
            # start = time.time()

            # # MPC
            self.mpc.update(x.reshape(7,), self.u, xref=self.ref_x)
            self.u = self.mpc.output()

            # end = time.time()
            # elapsed_time = end - start
            # self.elapsed_time_vector.append(elapsed_time)
            # if self.it % 500 == 0:   
            #         # print(f"Average elapsed time: {np.mean(np.array(elapsed_time_vector, dtype=float))}")
            #         self.get_logger().info('"%s"' % np.mean(np.array(self.elapsed_time_vector, dtype=float)))
            #         self.elapsed_time_vector = []
            # self.it += 1

            
            action = [-self.u[0], self.u[1]]
            action = np.clip(action, -20.0, 20.0)
        else:
            action = [0.0, 0.0]
        
        # -----------------------------------

        left_torq_msg.data = action[0]
        right_torq_msg.data = action[1]

        self.wheel_left_cmd_pub.publish(left_torq_msg)
        self.wheel_right_cmd_pub.publish(right_torq_msg)

        # self.check_parameters()


def main(args=None):
    rclpy.init(args=args)

    mpc_balance = MPC_Balance()

    rclpy.spin(mpc_balance)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    mpc_balance.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()