from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument(
            'debug',
            default_value='true',
            description='Enable debug visualization'
        ),
        DeclareLaunchArgument(
            'max_linear_speed',
            default_value='2.0',
            description='Maximum linear speed in m/s'
        ),
        DeclareLaunchArgument(
            'max_angular_speed',
            default_value='2.0',
            description='Maximum angular speed in rad/s'
        ),
        
        # TurtleSim node
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen'
        ),
        
        # Hand controller node
        Node(
            package='turtlehand',
            executable='hand_controller',
            name='hand_turtle_controller',
            output='screen',
            parameters=[{
                'debug': LaunchConfiguration('debug'),
                'max_linear_speed': LaunchConfiguration('max_linear_speed'),
                'max_angular_speed': LaunchConfiguration('max_angular_speed'),
            }]
        ),
    ])
