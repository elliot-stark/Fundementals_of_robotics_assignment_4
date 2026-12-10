from launch import LaunchDescription
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import IncludeLaunchDescription, ExecuteProcess, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        GroupAction([
            PushRosNamespace('ABot_01'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('camera_ros'),
                        'launch',
                        'camera.launch.py'
                    ])
                ])
            ),
        ]),
        GroupAction([
            PushRosNamespace('ABot_01'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('sllidar_ros2'),
                        'launch',
                        'sllidar_c1_launch.py'
                    ])
                ])
            ),
        ]),
        Node(
            package='assignment_4',
            namespace='ABot_01',
            executable='one_id',
            name='one_id',
            output='screen'
        ),
        # Node(
        #     package='assignment_4',
        #     namespace='ABot_01',
        #     executable='robot_navigation',
        #     name='robot_navigation',
        #     output='screen'
        # ),
        
        # Arduino serial bridge
        Node(
            package='assignment_4',
            namespace='ABot_01',
            executable='simple_abot_interface',
            name='simple_abot_interface',
            output='screen'
        ),
    ])
