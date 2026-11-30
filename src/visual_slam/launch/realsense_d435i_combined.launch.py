"""Map external D435i stereo and RGB-D topics without starting a camera driver."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    approx_sync = LaunchConfiguration('approx_sync')
    wait_imu_to_init = LaunchConfiguration('wait_imu_to_init')
    frame_id = LaunchConfiguration('frame_id')
    qos = LaunchConfiguration('qos')
    imu_topic = LaunchConfiguration('imu_topic')

    arguments = [
        DeclareLaunchArgument('rgb_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument(
            'depth_topic', default_value='/camera/camera/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument(
            'camera_info_topic', default_value='/camera/camera/color/camera_info'),
        DeclareLaunchArgument(
            'left_image_topic', default_value='/camera/camera/infra1/image_rect_raw'),
        DeclareLaunchArgument(
            'left_camera_info_topic', default_value='/camera/camera/infra1/camera_info'),
        DeclareLaunchArgument(
            'right_image_topic', default_value='/camera/camera/infra2/image_rect_raw'),
        DeclareLaunchArgument(
            'right_camera_info_topic', default_value='/camera/camera/infra2/camera_info'),
        DeclareLaunchArgument(
            'raw_imu_topic', default_value='/camera/camera/imu',
            description='Combined raw sensor_msgs/Imu input for the optional IMU filter.'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data',
            description='Filtered IMU topic, supplied externally or by this launch.'),
        DeclareLaunchArgument('odom_topic', default_value='/odom',
            description='External odometry input when odom_source is external.'),
        DeclareLaunchArgument('visual_odom_topic', default_value='/rtabmap/odom',
            description='Output of the stereo visual odometry node.'),
        DeclareLaunchArgument('odom_source', default_value='visual_odom',
            choices=['visual_odom', 'external']),
        DeclareLaunchArgument('use_imu_filter', default_value='false'),
        DeclareLaunchArgument('rtabmap_viz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('approx_sync', default_value='true'),
        DeclareLaunchArgument('wait_imu_to_init', default_value='false',
            description='Set true only when a filtered IMU topic is available.'),
        DeclareLaunchArgument('frame_id', default_value='camera_link'),
        DeclareLaunchArgument('qos', default_value='2',
            description='Image subscription QoS: 1 reliable, 2 best effort.'),
    ]

    def select_odometry(context):
        source = LaunchConfiguration('odom_source').perform(context)
        topic_arg = 'visual_odom_topic' if source == 'visual_odom' else 'odom_topic'
        return [SetLaunchConfiguration(
            'selected_odom_topic', LaunchConfiguration(topic_arg).perform(context))]

    stereo_remappings = [
        ('imu', imu_topic),
        ('left/image_rect', LaunchConfiguration('left_image_topic')),
        ('left/camera_info', LaunchConfiguration('left_camera_info_topic')),
        ('right/image_rect', LaunchConfiguration('right_image_topic')),
        ('right/camera_info', LaunchConfiguration('right_camera_info_topic')),
        ('odom', LaunchConfiguration('visual_odom_topic')),
    ]
    slam_remappings = [
        ('imu', imu_topic),
        ('rgb/image', LaunchConfiguration('rgb_topic')),
        ('rgb/camera_info', LaunchConfiguration('camera_info_topic')),
        ('depth/image', LaunchConfiguration('depth_topic')),
        ('odom', LaunchConfiguration('selected_odom_topic')),
    ]

    common_parameters = {
        'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        'frame_id': frame_id,
        'qos': ParameterValue(qos, value_type=int),
    }

    imu_filter = Node(
        package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
        name='imu_filter', output='screen',
        condition=IfCondition(LaunchConfiguration('use_imu_filter')),
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'use_mag': False,
            'world_frame': 'enu',
            'publish_tf': False,
        }],
        remappings=[
            ('imu/data_raw', LaunchConfiguration('raw_imu_topic')),
            ('imu/data', imu_topic),
        ],
    )

    visual_odometry = Node(
        package='rtabmap_odom', executable='stereo_odometry',
        name='stereo_odometry', output='screen',
        condition=LaunchConfigurationEquals('odom_source', 'visual_odom'),
        parameters=[{
            **common_parameters,
            'approx_sync': ParameterValue(approx_sync, value_type=bool),
            'wait_imu_to_init': ParameterValue(wait_imu_to_init, value_type=bool),
        }],
        remappings=stereo_remappings,
    )

    slam = Node(
        package='rtabmap_slam', executable='rtabmap',
        name='rtabmap', output='screen',
        parameters=[{
            **common_parameters,
            'subscribe_depth': True,
            'approx_sync': ParameterValue(approx_sync, value_type=bool),
        }],
        remappings=slam_remappings,
    )

    visualization = Node(
        package='rtabmap_viz', executable='rtabmap_viz',
        name='rtabmap_viz', output='screen',
        condition=IfCondition(LaunchConfiguration('rtabmap_viz')),
        parameters=[{
            **common_parameters,
            'subscribe_depth': True,
            'approx_sync': ParameterValue(approx_sync, value_type=bool),
        }],
        remappings=slam_remappings,
    )

    return LaunchDescription([
        *arguments,
        OpaqueFunction(function=select_odometry),
        imu_filter,
        visual_odometry,
        slam,
        visualization,
    ])
