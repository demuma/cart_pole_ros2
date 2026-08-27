from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='commander',
            executable='pid_command',  # In ROS 2 rufen wir den registrierten Entrypoint auf, nicht den Dateinamen
            name='commander_node',
            output='screen'
        )
    ])

