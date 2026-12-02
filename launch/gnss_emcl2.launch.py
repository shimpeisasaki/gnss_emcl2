"""Run EMCL2 with optional GNSS fusion and a saved-map server."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def localization_nodes(context):
    clock = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    }
    nodes = [
        Node(
            package='gnss_emcl2', executable='gnss_emcl2', name='gnss_emcl2', output='screen',
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
            parameters=[LaunchConfiguration('params_file'), clock, {
                'gnss_antenna_frame': LaunchConfiguration('antenna_frame'),
                'use_gnss_fusion': ParameterValue(
                    LaunchConfiguration('use_gnss_fusion'), value_type=bool),
                'use_gnss_reset': ParameterValue(
                    LaunchConfiguration('use_gnss_reset'), value_type=bool),
                'tf_broadcast': ParameterValue(
                    LaunchConfiguration('tf_broadcast'), value_type=bool),
            }],
            remappings=[
                ('scan', LaunchConfiguration('scan_topic')),
                ('map', LaunchConfiguration('map_topic')),
                ('gnss/map_pose', LaunchConfiguration('gnss_topic')),
                ('mcl_pose', LaunchConfiguration('pose_topic')),
                ('particlecloud', LaunchConfiguration('particlecloud_topic')),
                ('particle_cloud', LaunchConfiguration('particle_cloud_topic')),
            ],
        ),
    ]
    map_yaml = LaunchConfiguration('map').perform(context)
    if map_yaml:
        nodes.extend([
            Node(
                package='nav2_map_server', executable='map_server',
                name='gnss_emcl2_map_server', output='screen',
                parameters=[clock, {'yaml_filename': map_yaml}],
                remappings=[('map', LaunchConfiguration('map_topic'))],
            ),
            Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_gnss_emcl2', output='screen',
                parameters=[clock, {'autostart': True, 'node_names': ['gnss_emcl2_map_server']}],
            ),
        ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value='', description='Optional saved map YAML'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('map_topic', default_value='/localization/map'),
        DeclareLaunchArgument('gnss_topic', default_value='/gnss/map_pose'),
        DeclareLaunchArgument('pose_topic', default_value='/mcl_pose'),
        DeclareLaunchArgument('antenna_frame', default_value='gnss_antenna_link'),
        DeclareLaunchArgument('use_gnss', default_value='true'),
        DeclareLaunchArgument('use_gnss_fusion', default_value=LaunchConfiguration('use_gnss')),
        DeclareLaunchArgument('use_gnss_reset', default_value='false'),
        DeclareLaunchArgument('tf_broadcast', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('gnss_emcl2'), 'config', 'gnss_emcl2.param.yaml'])),
        DeclareLaunchArgument('particlecloud_topic', default_value='/particlecloud'),
        DeclareLaunchArgument('particle_cloud_topic', default_value='/particle_cloud'),
        OpaqueFunction(function=localization_nodes),
    ])
