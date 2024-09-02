from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

launch_args = [
        DeclareLaunchArgument('control', default_value=TextSubstitution(text='lqr')),
    ]

config = os.path.join(
      get_package_share_directory('gyrobro'),
      'config',
      'params.yaml'
      )

def launch_setup(context):
    ctrl_type = LaunchConfiguration('control').perform(context) # Here you'll get the runtime config value
    print(f"Starting {ctrl_type} control...")

    if ctrl_type == "lqr":
        node1 = Node(
                package='lqr_balance',
                executable='lqr_balance',
                namespace='',
                name='lqr',
                output='screen',
                parameters=[config]
            )
    elif ctrl_type == "pid":
        node1 = Node(
                package='pid_balance_cpp',
                executable='pid_balance_cpp',
                namespace='',
                output='screen',
                name='pid',
                parameters=[config]
            )
    elif ctrl_type == "mpc":
        node1 = Node(
                package='mpc_balance',
                executable='mpc_balance',
                namespace='',
                name='mpc',
                output='screen',
                parameters=[config]
            )
    else:
        node1 = Node(
                package='lqr_balance',
                executable='lqr_balance',
                namespace='',
                name='lqr',
                output='screen',
                parameters=[config]
            )

    return [node1]

def generate_launch_description():

    opfunc = OpaqueFunction(function = launch_setup)

    sim_node = Node(
            package='gyrobro_sim',
            executable='pybullet',
            name='sim',
            output='screen',
            parameters=[config]
        )
    
    ld = LaunchDescription(launch_args)
    ld.add_action(sim_node)
    ld.add_action(opfunc)

    return ld
