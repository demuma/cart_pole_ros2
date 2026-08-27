from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Spawner für den Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
        ],
        output='screen'
    )

    # 2. Spawner für deinen Cart Controller
    cart_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'cart_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
        ],
        output='screen'
    )

    # WICHTIG: Die robot_state_publisher_node wurde hier komplett entfernt!

    return LaunchDescription([
        joint_state_broadcaster_spawner,
        cart_controller_spawner
    ])
