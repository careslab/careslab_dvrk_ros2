from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
  return LaunchDescription([
      Node(
          package='dvrk_cares_rqt_plugin',
          executable='mainui',
          name='dvrk_mainui',
          output='screen',
      ),
      Node(
          package='dvrk_assistant_bridge',
          executable='bridge',
          name='dvrk_assistant_bridge',
          output='screen',
      ),
      Node(
          package='dvrk_autocamera',
          executable='camera_info_pub',
          name='camera_info_pub',
          output='screen',
      ),
    #   Node(
    #       package='dvrk_autocamera',
    #       executable='autocamera_control_node',
    #       name='autocamera_control_node',
    #       output='screen',
    #   )
  ])