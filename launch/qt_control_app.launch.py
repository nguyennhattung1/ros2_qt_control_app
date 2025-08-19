from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Declare arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    
    # Qt Control Application Node
    qt_control_app_node = Node(
        package='ros2_qt_control_app',
        executable='ros2_qt_control_app_node',
        name='qt_control_app',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time
        }],
        remappings=[
            ('/cmd_vel', '/cmd_vel'),
            ('/map', '/map'),
            ('/scan', '/scan')
        ]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        qt_control_app_node
    ])
