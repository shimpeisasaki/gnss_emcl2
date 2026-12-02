"""Start the GPS-AMCL localizer against an existing map, scan, and TF tree."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def localization_nodes(context):
    clock = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    }
    parameters_file = LaunchConfiguration('params_file').perform(context)
    parameters = [parameters_file] if parameters_file else []
    return [
        Node(
            package='gnss_emcl2', executable='gnss_emcl2', name='gnss_emcl2', output='screen',
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
            parameters=parameters + [clock, {
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'global_frame_id': 'map',
                'scan_topic': LaunchConfiguration('scan_topic'),
                'map_topic': LaunchConfiguration('map_topic'),
                'first_map_only': True,
                'gnss_antenna_frame': LaunchConfiguration('antenna_frame'),
                'use_gnss': ParameterValue(LaunchConfiguration('use_gnss'), value_type=bool),
                'tf_broadcast': ParameterValue(
                    LaunchConfiguration('tf_broadcast'), value_type=bool),
            }],
            remappings=[
                ('gnss/map_pose', LaunchConfiguration('gnss_topic')),
                ('amcl_pose', LaunchConfiguration('pose_topic')),
                ('particlecloud', LaunchConfiguration('particlecloud_topic')),
                ('particle_cloud', LaunchConfiguration('particle_cloud_topic')),
            ],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_gnss_emcl2', output='screen',
            parameters=[clock, {'autostart': True, 'node_names': ['gnss_emcl2']}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('map_topic', default_value='/localization/map'),
        DeclareLaunchArgument('gnss_topic', default_value='/gnss/map_pose'),
        DeclareLaunchArgument('pose_topic', default_value='/mcl_pose'),
        DeclareLaunchArgument('antenna_frame', default_value='gnss_antenna_link'),
        DeclareLaunchArgument('use_gnss', default_value='true'),
        DeclareLaunchArgument('tf_broadcast', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),

        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('particlecloud_topic', default_value='/particlecloud'),
        DeclareLaunchArgument('particle_cloud_topic', default_value='/particle_cloud'),
        OpaqueFunction(function=localization_nodes),
    ])
