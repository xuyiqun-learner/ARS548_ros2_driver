from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Declare launch arguments
    tunnel_id_arg = DeclareLaunchArgument(
        'tunnel_id',
        default_value='0',
        description='Tunnel ID for radar connection'
    )
    
    host_ip_arg = DeclareLaunchArgument(
        'host_ip',
        default_value='192.168.12.38',
        description='Host IP address'
    )
    
    radar_ip_arg = DeclareLaunchArgument(
        'radar_ip',
        default_value='192.168.12.15',
        description='Radar IP address'
    )
    
    multicast_group_arg = DeclareLaunchArgument(
        'multicast_group',
        default_value='224.0.2.2',
        description='Multicast group address'
    )
    
    multicast_port_arg = DeclareLaunchArgument(
        'multicast_port',
        default_value='42102',
        description='Multicast port'
    )
    
    buffer_size_arg = DeclareLaunchArgument(
        'buffer_size',
        default_value='36000',
        description='UDP receive buffer size'
    )

    # Get launch configurations
    tunnel_id = LaunchConfiguration('tunnel_id')
    host_ip = LaunchConfiguration('host_ip')
    radar_ip = LaunchConfiguration('radar_ip')
    multicast_group = LaunchConfiguration('multicast_group')
    multicast_port = LaunchConfiguration('multicast_port')
    buffer_size = LaunchConfiguration('buffer_size')

    # Create nodes
    udp_receive_parser_node = Node(
        package='radar_parser',
        executable='udp_receive_parser_node',
        name='udp_receive_parser_node',
        parameters=[
            {'tunnel_id': tunnel_id},
            {'host_ip': host_ip},
            {'radar_ip': radar_ip},
            {'multicast_group': multicast_group},
            {'multicast_port': multicast_port},
            {'buffer_size': buffer_size},
        ],
        output='screen'
    )

    pointcloud_viz_node = Node(
        package='radar_parser',
        executable='radar_pointcloud_viz',
        name='pointcloud_viz',
        output='screen'
    )

    # Create launch description
    ld = LaunchDescription([
        tunnel_id_arg,
        host_ip_arg,
        radar_ip_arg,
        multicast_group_arg,
        multicast_port_arg,
        buffer_size_arg,
        udp_receive_parser_node,
        pointcloud_viz_node,
    ])

    return ld
