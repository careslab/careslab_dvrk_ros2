from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build_static_transform_publisher(context, *args, **kwargs):
    transform = LaunchConfiguration('transform').perform(context).split()

    if len(transform) != 6:
        raise ValueError(
            "The 'transform' argument must contain exactly six values: "
            "x y z yaw pitch roll"
        )

    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', transform[0],
                '--y', transform[1],
                '--z', transform[2],
                '--yaw', transform[3],
                '--pitch', transform[4],
                '--roll', transform[5],
                '--frame-id', 'ecm_roll_link',
                '--child-frame-id', 'fake_camera_link',
            ],
            output='screen',
        )
    ]


def generate_launch_description():
    transform = LaunchConfiguration(
        'transform',
        default='0.00449585 0.0082469 0.003321 1.57079632679 0.0 0.0',
    )

    fakecam_node = Node(
        package='fakecam',
        executable='fakecam_node',
        name='fakecam_node',
        parameters=[{
            'calibration_file_uri_left': 'package://fakecam/data/camera_parameters_left.txt',
            'calibration_file_uri_right': 'package://fakecam/data/camera_parameters_right.txt',
            'camera_name': 'fake_stereo',
            'transform': transform,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'transform',
            default_value='0.00449585 0.0082469 0.003321 1.57079632679 0.0 0.0',
            description='Initial transform as: x y z yaw pitch roll',
        ),
        fakecam_node,
        OpaqueFunction(function=build_static_transform_publisher),
    ])
