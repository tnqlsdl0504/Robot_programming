from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('show_image', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('twolink_gazebo'),
                'launch',
                'gazebo.launch.py'
            ])),
            launch_arguments={'use_gazebo': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),

        Node(
            package='marker_detection',
            executable='detection_realsense',
            parameters=[{'marker_id': 7}],
            output='screen'
        ),

        Node(
            package='twolink_servo',
            executable='controller',
            parameters=[{'continuous_rotation': True}],
            output='screen'
        ),

        Node(
            package='twolink_servo',
            executable='virtual_robot',
            output='screen',
            parameters=[{
                'show_image': ParameterValue(
                    LaunchConfiguration('show_image'),
                    value_type=bool
                )
            }],
        ),
    ])