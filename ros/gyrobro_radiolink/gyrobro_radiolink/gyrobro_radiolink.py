import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool


class GyrobroRadiolink(Node):

    def __init__(self):
        super().__init__('radiolink')

        self.cli = self.create_client(SetBool, 'gyrobro_mode')
        self.req = SetBool.Request()

        self.joy_sub = self.create_subscription(
                            Joy,
                            "joy",
                            self.joy_callback,
                            10)
        
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel_gyrobro', 10)
        self.cmd_vel_msg = Twist()

        timer_period = 0.01  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

        self.ref_vel_x = 0.0
        self.ref_vel_z = 0.0

        self.R1 = 0
        self.R1_cur = 0
        self.pre_R1 = 0

        self.robot_mode = False

    def joy_callback(self, msg : Joy):
        # self.get_logger().info('Hello')
        self.ref_vel_x = -msg.axes[2] * 10
        self.ref_vel_z = -msg.axes[0] * 1

        if msg.axes[5] > 0:
            self.R1 = 0
        else:
            self.R1 = 1

    def send_request(self, mode : bool):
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

        if self.R1 == 1 and self.pre_R1 == 0:
            # self.get_logger().info('Clicked!')
            self.robot_mode = not self.robot_mode
            resp = self.send_request(self.robot_mode)
            
        
        if self.robot_mode is True:
            self.cmd_vel_msg.linear.x = self.ref_vel_x
            self.cmd_vel_msg.angular.z = self.ref_vel_z
        else:
            self.cmd_vel_msg.linear.x = 0.0
            self.cmd_vel_msg.angular.z = 0.0

        self.cmd_vel_pub.publish(self.cmd_vel_msg)
        # self.get_logger().info('Publishing: "%s"' % self.cmd_vel_msg.linear.x)
        
        self.pre_R1 = self.R1


def main(args=None):
    rclpy.init(args=args)

    radiolink = GyrobroRadiolink()

    rclpy.spin(radiolink)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    radiolink.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()