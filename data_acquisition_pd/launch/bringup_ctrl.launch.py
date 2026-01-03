from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='game_controller_node',
            name='game_controller_node',
            output='screen',
            parameters=[{'use_sim_time': True}]),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_node',
            output='screen',
            parameters=[{'use_sim_time': True, 'require_enable_button': False, 'axis_linear.x': 1, 'scale_linear.x': 0.3, 'axis_angular.z': 3,
                          'enable_turbo_button': 10, 'publish_stamped_twist': False, 'joy_config':'ps4'}],
            remappings=[('/cmd_vel', '/diff_drive_base_controller/cmd_vel_unstamped')])])
