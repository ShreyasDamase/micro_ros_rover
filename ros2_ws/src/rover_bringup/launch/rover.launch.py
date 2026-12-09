"""Start the whole rover software (perception + safety + behaviour action servers).

  ros2 launch rover_bringup rover.launch.py

Then give the robot a goal:
  ros2 action send_goal /rover/go_to_color rover_interfaces/action/GoToColor "{color: orange}" --feedback
  ros2 action send_goal /rover/explore_room rover_interfaces/action/ExploreRoom "{duration: 60.0}" --feedback
Software stop / resume:
  ros2 service call /rover/safety_monitor/enable std_srvs/srv/SetBool "{data: false}"

Graph (namespace /rover):
  camera -> color_detector -> detections ------------------> go_to_color_server  -.
  camera -> obstacle_detector -> obstacle_ahead, blocked_*  -> explore_room_server -+-> cmd_vel_raw
  phone IMU ------------------------------------------------------------------------'      |
                    safety_monitor (obstacle stop, hit/stuck -> hit) <---------------------'
                                   |  -> /cmd_vel -> micro-ROS Agent -> ESP32
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rover_bringup'), 'config', 'rover.yaml')
    camera = LaunchConfiguration('camera_topic')
    camera_info = LaunchConfiguration('camera_info_topic')
    imu = LaunchConfiguration('imu_topic')
    log_level = LaunchConfiguration('log_level')
    ns = 'rover'

    def node(pkg, exe, name, remaps):
        return Node(package=pkg, executable=exe, name=name, namespace=ns, parameters=[config],
                    remappings=remaps, ros_arguments=['--log-level', log_level], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('camera_topic', default_value='/asr_android_22/camera/image/compressed'),
        DeclareLaunchArgument('camera_info_topic', default_value='/asr_android_22/camera/camera_info'),
        DeclareLaunchArgument('imu_topic', default_value='/asr_android_22/imu'),
        DeclareLaunchArgument('log_level', default_value='info', description='info | warn | error'),

        # perception
        node('rover_vision', 'color_detector', 'color_detector',
             [('image/compressed', camera), ('camera_info', camera_info),
              ('debug_image/compressed', 'color_debug_image/compressed')]),
        node('rover_vision', 'obstacle_detector', 'obstacle_detector',
             [('image/compressed', camera), ('debug_image/compressed', 'obstacle_debug_image/compressed')]),

        # safety layer: the ONLY node that writes /cmd_vel
        node('rover_behaviors', 'safety_monitor', 'safety_monitor',
             [('cmd_vel_in', 'cmd_vel_raw'), ('cmd_vel_out', '/cmd_vel'), ('imu', imu)]),

        # behaviours (action servers) -> cmd_vel_raw
        node('rover_behaviors', 'go_to_color_server', 'go_to_color_server',
             [('cmd_vel', 'cmd_vel_raw'), ('imu', imu)]),
        node('rover_behaviors', 'explore_room_server', 'explore_room_server',
             [('cmd_vel', 'cmd_vel_raw'), ('imu', imu)]),
    ])
