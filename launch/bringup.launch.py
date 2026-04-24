import os
import yaml
from launch.actions import IncludeLaunchDescription,ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
from launch.actions import TimerAction, Shutdown
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit


launch_params = yaml.safe_load(open(os.path.join(
    get_package_share_directory('rmd_driver'), 'config', 'launch_params.yaml')))
node_params = os.path.join(
    get_package_share_directory('rmd_driver'), 'config', 'node_params.yaml')

def generate_launch_description():

    motor_node = Node(
        package='rmd_driver',
        executable='control_node',
        output='both',
        emulate_tty=True,
        parameters=[node_params],
        on_exit=Shutdown(),
        ros_arguments=['--ros-args', '--log-level',
                       'control_node:='+launch_params['rmd_driver_log_level']],
    )


    return LaunchDescription([
        # PushRosNamespace('gimbal'),
        motor_node,
    ])
