from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directories
    temi_v1_dir = get_package_share_directory('temi_v1')
    qt_app_dir = get_package_share_directory('ros2_qt_control_app')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    # Include Gazebo simulation
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(temi_v1_dir, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'headless': 'False'
        }.items()
    )
    
    # Include control and SLAM after a delay to ensure Gazebo is ready
    control_slam_launch = TimerAction(
        period=5.0,  # Wait 5 seconds for Gazebo to start
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(temi_v1_dir, 'launch', 'control_and_slamtec.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time
                }.items()
            )
        ]
    )
    
    # Launch Qt control application after everything else is ready
    qt_app_launch = TimerAction(
        period=8.0,  # Wait 8 seconds for all systems to be ready
        actions=[
            Node(
                package='ros2_qt_control_app',
                executable='ros2_qt_control_app_node',
                name='qt_control_app',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time
                }]
            )
        ]
    )
    
    return LaunchDescription([
        gazebo_launch,
        control_slam_launch,
        qt_app_launch
    ])
