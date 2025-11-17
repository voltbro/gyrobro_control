from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions

launch_args = [
    DeclareLaunchArgument("control", default_value=TextSubstitution(text="mpc")),
    # DeclareLaunchArgument("control", default_value=TextSubstitution(text="rl")),
    # DeclareLaunchArgument('joy_dev', default_value='/dev/input/js0'),
    DeclareLaunchArgument(
        "filename", default_value=TextSubstitution(text="default_file.txt")
    ),
]

config = os.path.join(get_package_share_directory("gyrobro"), "config", "params.yaml")


def launch_setup(context):
    ctrl_type = LaunchConfiguration("control").perform(context)
    filename = LaunchConfiguration("filename").perform(context)

    print(f"Starting {ctrl_type} control with dataset filename {filename}...")

    if ctrl_type == "lqr":
        node1 = Node(
            package="lqr_balance_cpp",
            executable="lqr_balance_cpp",
            namespace="",
            name="lqr",
            output="screen",
            parameters=[config],
        )
    elif ctrl_type == "pid":
        node1 = Node(
            package="pid_balance_cpp",
            executable="pid_balance_cpp",
            namespace="",
            name="pid",
            output="screen",
            parameters=[config],
        )
    elif ctrl_type == "mpc":
        node1 = Node(
            package="mpc_balance_cpp",
            executable="mpc_balance_cpp",
            namespace="",
            name="mpc",
            output="screen",
            parameters=[config],
        )
    elif ctrl_type == "rl":
        node1 = Node(
            package="rl_balance_cpp",
            executable="rl_balance_cpp",
            namespace="",
            name="rl",
            output="screen",
            parameters=[config, {"filename": filename}],
        )
    else:
        node1 = Node(
            package="mpc_balance_cpp",
            executable="mpc_balance_cpp",
            namespace="",
            name="mpc",
            output="screen",
            parameters=[config, {"filename": filename}],
        )

    return [node1]


def generate_launch_description():
    opfunc = OpaqueFunction(function=launch_setup)

    # joy_dev = launch.substitutions.LaunchConfiguration('joy_dev')

    # sim_node = Node(
    #         package='gyrobro_sim',
    #         executable='pybullet',
    #         name='sim',
    #         parameters=[config]
    #     )
    radiolink_node = Node(
        package="gyrobro_radiolink",
        executable="gyrobro_radiolink",
        name="radiolink",
        output="screen",
        parameters=[config],
        on_exit=launch.actions.Shutdown(),
    )

    bhi360_node = Node(
        package="bhi360_imu_node",
        executable="bhi360_imu_node",
        name="bhi360_imu",
        output="screen",
        parameters=[config],
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[
            {
                "dev": "/dev/input/js0",
                "deadzone": 0.0,
                "autorepeat_rate": 20.0,
            }
        ],
    )

    control_node = Node(
        package="composition-test",
        executable="compositor",
        name="lqr",
        output="screen",
        parameters=[config],
    )

    ld = LaunchDescription(launch_args)
    ld.add_action(joy_node)
    ld.add_action(radiolink_node)
    ld.add_action(bhi360_node)
    ld.add_action(opfunc)
    # ld.add_action(control_node)

    return ld
