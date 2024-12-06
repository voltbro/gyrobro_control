import scipy.signal
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool
import scipy
import numpy as np

SLOW = 3.0
NORMAL = 20.0
FAST = 50.0


class GyrobroRadiolink(Node):
    def __init__(self):
        super().__init__("radiolink")

        self.cli = self.create_client(SetBool, "gyrobro_mode")
        self.req = SetBool.Request()

        self.joy_sub = self.create_subscription(Joy, "joy", self.joy_callback, 10)

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel_gyrobro", 10)
        self.cmd_vel_msg = Twist()

        timer_period = 0.05  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

        self.ref_vel_x = 0.0
        self.ref_vel_z = 0.0
        self.vel_coeff = SLOW

        self.R1 = 0
        # self.R1_cur = 0
        self.pre_R1 = 0
        self.R2 = 1
        self.L2 = 0

        self.robot_mode = False
        # self.vel_mode = 0

        self.b_lpf, self.a_lpf = scipy.signal.iirfilter(
            1, Wn=5.0, fs=40, btype="low", ftype="butter"
        )
        self.z_lpf = np.zeros(self.b_lpf.size - 1)

        self.d_ref_vel = 0.0
        self.pre_ref_vel = 0.0
        self.out_ref_vel = 0.0
        self.in_ref_vel = 0.0

    def joy_callback(self, msg: Joy):
        # self.get_logger().info('Hello')
        self.ref_vel_x = -msg.axes[2]
        # if abs(self.ref_vel_x) < 0.15:
        #     self.ref_vel_x = 0.0
        # self.get_logger().info(f"{self.ref_vel_x}")

        self.ref_vel_z = -msg.axes[0] * 1
        if abs(self.ref_vel_z) < 0.1:
            self.ref_vel_z = 0.0

        if msg.axes[5] > 0.5:
            self.R1 = 0
        elif msg.axes[5] < -0.5:
            self.R1 = 1

        if msg.axes[6] > 0.5:
            self.vel_coeff = FAST
        elif abs(msg.axes[6]) < 0.5:
            self.vel_coeff = NORMAL
        elif msg.axes[6] < -0.5:
            self.vel_coeff = SLOW

        if msg.axes[4] > 0.5:
            self.R2 = 0
        elif abs(msg.axes[4]) < 0.5:
            self.R2 = 1
        elif msg.axes[4] < -0.5:
            self.R2 = 3

    def send_request(self, mode: bool):
        # self.get_logger().info(f'mode: {mode}')
        self.req.data = mode
        self.future = self.cli.call_async(self.req)
        # rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()

    def timer_callback(self):
        # self.get_logger().info('X: "%s"' % self.ref_vel_x)
        # self.get_logger().info('R1: "%s"' % self.R1)
        # self.get_logger().info('R1 pre: "%s"' % self.pre_R1)
        self.R1_cur = self.R1

        if self.R1_cur == 1 and self.pre_R1 == 0:
            self.get_logger().info("Clicked!")
            self.robot_mode = not self.robot_mode
            resp = self.send_request(self.robot_mode)

        if self.robot_mode is True and self.R2 == 0:
            ref_vel_x_ = self.ref_vel_x * self.vel_coeff
            if abs(ref_vel_x_) < (0.2 * self.vel_coeff):
                ref_vel_x_ = 0.0
            res, self.z_lpf = scipy.signal.lfilter(
                self.b_lpf, self.a_lpf, [ref_vel_x_], zi=self.z_lpf
            )

            # self.in_ref_vel = self.ref_vel_x * self.vel_coeff
            # self.d_ref_vel = self.in_ref_vel - self.pre_ref_vel
            # self.out_ref_vel = self.in_ref_vel - K_LPF*self.d_ref_vel
            # self.pre_ref_vel = self.in_ref_vel

            # if abs(ref_vel_x_) < (0.2 * self.vel_coeff) or abs(res[0]) < (
            #     0.2 * self.vel_coeff
            # ):
            #     self.cmd_vel_msg.linear.x = 0.0
            # else:
            #     if ref_vel_x_ > 0:
            #         self.cmd_vel_msg.linear.x = res[0] - (0.2 * self.vel_coeff)
            #     else:
            #         self.cmd_vel_msg.linear.x = res[0] + (0.2 * self.vel_coeff)
            self.cmd_vel_msg.linear.x = res[0]
            # self.get_logger().info('Publishing: "%s"' % self.cmd_vel_msg.linear.x)

            self.cmd_vel_msg.angular.z = self.ref_vel_z * 2.0
        else:
            self.cmd_vel_msg.linear.x = 0.0
            self.cmd_vel_msg.angular.z = 0.0

        self.cmd_vel_pub.publish(self.cmd_vel_msg)
        # self.get_logger().info('Publishing: "%s"' % self.vel_coeff)

        self.pre_R1 = self.R1_cur


def main(args=None):
    rclpy.init(args=args)

    radiolink = GyrobroRadiolink()

    rclpy.spin(radiolink)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    radiolink.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
