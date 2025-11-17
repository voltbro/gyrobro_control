import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from sensor_msgs.msg import Imu, JointState
import csv
import os

CONTROL_TYPE = "RL"

# if CONTROL_TYPE == "MPC":
state_topic = "/filtered_state"
# else:
#     state_topic = "/raw_state"


class CSVLogger(Node):
    def __init__(self):
        super().__init__("csv_logger")

        # Объявляем параметр filename с дефолтным значением ""
        self.declare_parameter("filename", "")
        # Получаем параметр filename
        filename = self.get_parameter("filename").get_parameter_value().string_value
        self.get_logger().info(f"Received filename parameter: {filename}")

        # Подписки
        self.create_subscription(
            Float64MultiArray,
            state_topic,
            self.filtered_state_callback,
            10,  # raw_state
        )
        if CONTROL_TYPE == "MPC":
            self.create_subscription(
                Float64MultiArray, "/ref_state", self.ref_state_callback, 10
            )
            self.create_subscription(Imu, "/bhi360/imu", self.imu_callback, 10)
            self.create_subscription(
                JointState, "/wheels/state", self.wheel_state_callback, 10
            )
        self.create_subscription(
            Float64, "/wheels/right/voltage", self.right_voltage_callback, 10
        )
        self.create_subscription(
            Float64, "/wheels/left/voltage", self.left_voltage_callback, 10
        )

        # Буферы для последних сообщений
        self.filtered_state = None
        self.raw_state = None
        self.ref_state = None
        self.right_voltage = None
        self.left_voltage = None
        self.imu_data = None
        self.wheel_state = None

        # Открываем CSV-файл (каждый раз создаётся новый, старый перезаписывается)
        filename = f"gyrobro_rl_data_{filename}.csv"
        self.csv_file = open(filename, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)

        # Записываем заголовки
        header = ["time"]
        # header += [f"filtered_state_{i}" for i in range(7)]
        # header += [f"ref_state_{i}" for i in range(7)]
        # header += ["right_voltage", "left_voltage"]

        header += [
            "theta_l",
            "d_theta_l",
            "theta_r",
            "d_theta_r",
            "psi",
            "phi",
            "ref_vel",
        ]
        if CONTROL_TYPE == "MPC":
            header += [
                "ref_i_theta",
                "ref_theta",
                "ref_psi",
                "ref_d_theta",
                "ref_d_psi",
                "ref_phi",
                "ref_d_phi",
            ]
            header += [
                "imu/angular_velocity/x",
                "imu/angular_velocity/y",
                "imu/angular_velocity/z",
                "imu/linear_acceleration/x",
                "imu/linear_acceleration/y",
                "imu/linear_acceleration/z",
                "imu/orientation/x",
                "imu/orientation/y",
                "imu/orientation/z",
                "imu/orientation/w",
            ]
            header += [
                "wheel_state/left/angle",
                "wheel_state/right/angle",
                "wheel_state/left/velocity",
                "wheel_state/right/velocity",
            ]
        header += ["/wheels/left/voltage", "/wheels/right/voltage"]
        self.csv_writer.writerow(header)

        print("Logger started")

    def imu_callback(self, msg: Imu):
        self.imu_data = [0.0] * 10
        self.imu_data[0] = msg.angular_velocity.x
        self.imu_data[1] = msg.angular_velocity.y
        self.imu_data[2] = msg.angular_velocity.z
        self.imu_data[3] = msg.linear_acceleration.x
        self.imu_data[4] = msg.linear_acceleration.y
        self.imu_data[5] = msg.linear_acceleration.z
        self.imu_data[6] = msg.orientation.x
        self.imu_data[7] = msg.orientation.y
        self.imu_data[8] = msg.orientation.z
        self.imu_data[9] = msg.orientation.w
        self.try_write_row()

    def wheel_state_callback(self, msg: JointState):
        self.wheel_state = [0.0] * 4
        self.wheel_state[0:2] = msg.position[0:2]
        self.wheel_state[2:4] = msg.velocity[0:2]
        self.try_write_row()

    def filtered_state_callback(self, msg):
        self.filtered_state = msg.data[:7]
        self.try_write_row()

    def ref_state_callback(self, msg):
        self.ref_state = msg.data[:7]
        self.try_write_row()

    def right_voltage_callback(self, msg):
        self.right_voltage = msg.data
        self.try_write_row()

    def left_voltage_callback(self, msg):
        self.left_voltage = msg.data
        self.try_write_row()

    def try_write_row(self):
        if (
            self.filtered_state is not None
            # and self.ref_state is not None
            and self.left_voltage is not None
            and self.right_voltage is not None
            # and self.wheel_state is not None
        ):
            now = self.get_clock().now().to_msg()
            time_now = now.sec + now.nanosec * 1e-9

            row = [time_now]
            row += self.filtered_state
            if CONTROL_TYPE == "MPC":
                row += self.ref_state
                row += self.imu_data
                row += self.wheel_state
            row += [self.left_voltage, self.right_voltage]

            self.csv_writer.writerow(row)
            self.csv_file.flush()  # на всякий случай сбрасываем буфер

            # Обнуляем, чтобы ждать новые данные со всех топиков
            self.filtered_state = None
            self.ref_state = None
            self.left_voltage = None
            self.right_voltage = None
            self.wheel_state = None

    def destroy_node(self):
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CSVLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
