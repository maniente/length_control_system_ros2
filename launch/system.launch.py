import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Percorso al file di configurazione
    config_file = os.path.join(
        get_package_share_directory('length_control_system'),
        'config',
        'pid_config.yaml'
    )

    # Nodo PID Standalone
    pid_node = Node(
        package='length_control_system',
        executable='pid_controller_node',
        name='pid_controller_node',
        parameters=[config_file],
        output='screen'
    )

    # Nodo UDP Bridge
    udp_bridge_node = Node(
        package='length_control_system',
        executable='udp_bridge_node',
        name='udp_bridge_node',
        parameters=[config_file],
        output='screen'
    )

    return LaunchDescription([
        pid_node,
        udp_bridge_node
    ])
