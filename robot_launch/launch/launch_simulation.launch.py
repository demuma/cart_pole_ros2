import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # 1. Pfade zu den beteiligten Paketen ermitteln
    desc_share = get_package_share_directory('robot_description')
    launch_share = get_package_share_directory('robot_launch')
    control_share = get_package_share_directory('robot_control')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    # 2. Launch-Argumente deklarieren (Entspricht deinen <arg> Tags)
    # Hinweis: ROS 2 Gazebo Classic unterstützt 'paused' nicht mehr direkt als Argument, 
    # kann aber falls nötig über gazebo_ros/gzserver Parameter gelöst werden.
    arg_gui = DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI anzeigen')
    arg_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true', description='Simulationszeit nutzen')
    arg_pole_start_effort = DeclareLaunchArgument(
        'pole_start_effort',
        default_value='0.5',
        description='Kurzer Startimpuls in Nm, damit das exakt aufrechte Pendel faellt',
    )

    # 3. Xacro-Datei live parsen und in den 'robot_description' Parameter laden
    xacro_file = os.path.join(desc_share, 'robot', 'cart_pole.urdf.xacro')
    # Falls dein Xacro Argumente benötigt, könnten sie hier via mappings={'name': wert} übergeben werden
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 4. Robot State Publisher konfigurieren (Wichtig: Übergibt die URDF an ros2_control und Rviz)
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )

    # 5. Gazebo Classic mit deiner spezifischen Welt starten
    world_path = os.path.join(launch_share, 'worlds', 'robomaster_rale.world')
    launch_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_path,
            'gui': LaunchConfiguration('gui'),
            'server_required': 'true',
            'client_required': 'true'
        }.items()
    )

    # 6. Spawner-Node: Setzt den Roboter an die exakten Koordinaten in Gazebo (z=1.225)
    node_spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description', 
            '-entity', 'cart_pole',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '1.225'
        ],
        output='screen'
    )

    # 7. Inkludieren des Steuerungs-Launchfiles (robot_control.launch.py)
    launch_robot_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(control_share, 'launch', 'robot_control.launch.py')
        )
    )

    # At exactly zero radians gravity produces no torque.  Humble's
    # gazebo_ros2_control does not apply the configured state initial_value to
    # this passive joint, so give it a single, small and reproducible impulse.
    kick_pole = ExecuteProcess(
        cmd=[
            'gz', 'joint',
            '--model-name', 'cart_pole',
            '--joint-name', 'pole_joint',
            '--force', LaunchConfiguration('pole_start_effort'),
        ],
        output='screen',
    )

    # Gazebo creates the controller_manager from the plugin embedded in the
    # spawned robot.  Start the spawners only after that robot exists.
    start_control_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=node_spawn_entity,
            on_exit=[kick_pole, launch_robot_control],
        )
    )

    # Rückgabe aller Launch-Aktionen
    return LaunchDescription([
        arg_gui,
        arg_sim_time,
        arg_pole_start_effort,
        node_robot_state_publisher,
        launch_gazebo,
        node_spawn_entity,
        start_control_after_spawn
    ])
