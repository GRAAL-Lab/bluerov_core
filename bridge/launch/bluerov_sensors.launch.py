from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    dvl_ip = LaunchConfiguration('dvl_ip')
    sonar_ip = LaunchConfiguration('sonar_ip')
    host_ip = LaunchConfiguration('host_ip')
    ugps_enabled = LaunchConfiguration('ugps_enabled')
    ugps_url = LaunchConfiguration('ugps_url')
    camera_enabled = LaunchConfiguration('camera_enabled')
    camera_port = LaunchConfiguration('camera_port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'dvl_ip',
            default_value='192.168.2.95',
            description='Water Linked A50 DVL IP address',
        ),
        DeclareLaunchArgument(
            'sonar_ip',
            default_value='192.168.2.50',
            description='Water Linked Sonar 3D-15 IP address',
        ),
        DeclareLaunchArgument(
            'host_ip',
            default_value='192.168.2.1',
            description="This computer's sensor-network IPv4 address",
        ),
        DeclareLaunchArgument(
            'ugps_enabled',
            default_value='true',
            description='Start the Water Linked UGPS G2 ROS interface',
        ),
        DeclareLaunchArgument(
            'ugps_url',
            default_value='http://192.168.2.94',
            description='Water Linked UGPS G2 HTTP API URL',
        ),
        DeclareLaunchArgument(
            'camera_enabled',
            default_value='false',
            description='Start the optional headless UDP video viewer',
        ),
        DeclareLaunchArgument(
            'camera_port',
            default_value='5601',
            description='UDP port for the ROS H.264 RTP camera stream',
        ),
        Node(
            package='bridge',
            executable='bridge_node',
            name='mavlink_bridge',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('bridge'),
                    'param',
                    'bridge.yaml',
                ])
            ],
        ),
        Node(
            package='bridge',
            executable='bluerov_video_viewer_node',
            condition=IfCondition(camera_enabled),
            name='bluerov_video_viewer',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('bridge'),
                    'param',
                    'bluerov_video.yaml',
                ]),
                {
                    'port': ParameterValue(camera_port, value_type=int),
                    'show_window': False,
                    'publish_ros_topic': True,
                },
            ],
            remappings=[
                ('image_raw', '/camera/image_raw'),
                ('camera_info', '/camera/camera_info'),
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('sonar3d'),
                    'launch',
                    'sonar3d.launch.py',
                ])
            ),
            launch_arguments={
                'sonar_ip': sonar_ip,
                'local_interface_ip': host_ip,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('dvl_a50'),
                    'launch',
                    'dvl_a50.launch.py',
                ])
            ),
            launch_arguments={'ip_address': dvl_ip}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('uwgpsg2_ros2_interface'),
                    'launch',
                    'start_waterlinked_interface_bttm_side.launch.py',
                ])
            ),
            condition=IfCondition(ugps_enabled),
            launch_arguments={'ugps_url': ugps_url}.items(),
        ),
    ])
