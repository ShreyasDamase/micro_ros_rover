"""Start EVERYTHING the rover needs on the host in one command (the demo launch).

  ros2 launch rover_bringup robot.launch.py                                  # keyboard console + all behaviours
  ros2 launch rover_bringup robot.launch.py mode:=manual                     # only hand driving, no phone needed
  ros2 launch rover_bringup robot.launch.py mode:=go_to_color color:=green   # auto-start: find + drive to a cube
  ros2 launch rover_bringup robot.launch.py mode:=explore duration:=120.0    # auto-start: roam the room
  ros2 launch rover_bringup robot.launch.py phone:=asr_android_23            # another phone
  ros2 launch rover_bringup robot.launch.py verbose:=true                    # show every node's INFO logs

Quiet by default (verbose:=false): the other nodes print only warnings/errors, so the rover_teleop console
stays readable. Their full logs are still in ~/.ros/log/.

Started:
  micro-ROS Agent (UDP)   ESP32 <-> ROS 2 graph  (/cmd_vel -> motors)          agent:=false to skip
  foxglove_bridge         ROS 2 graph -> Foxglove app (ws://localhost:8687)   foxglove:=false to skip
Keyboard console: run it in a SECOND terminal (like teleop_twist_keyboard - a keyboard program inside
`ros2 launch` shares the terminal with the launch tools and loses key presses):
  ros2 run rover_teleop rover_teleop      drive (u i o / j k l / m , .), 1-5 = go to a colour, r = explore,
                                          0 = cancel, h = help
  rover.launch.py         perception + safety_monitor + action servers (/rover), needs the phone; not in mode:=manual
  goal sender             mode go_to_color / explore: sends that goal `goal_delay` seconds after start
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODES = ('idle', 'manual', 'go_to_color', 'explore')


def mode_actions(context):
    """Actions that depend on the chosen mode (evaluated once the launch arguments are known)."""
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in MODES:
        raise RuntimeError(f"mode:={mode} is unknown, use one of {', '.join(MODES)}")
    phone = LaunchConfiguration('phone').perform(context)
    log_level = 'info' if LaunchConfiguration('verbose').perform(context) == 'true' else 'warn'
    delay = float(LaunchConfiguration('goal_delay').perform(context))

    if mode == 'manual':
        return [LogInfo(msg='mode manual: only hand driving (behaviour keys need the default mode)')]

    bringup_launch = os.path.join(get_package_share_directory('rover_bringup'), 'launch')
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_launch, 'rover.launch.py')),
        launch_arguments={
            'camera_topic': f'/{phone}/camera/image/compressed',
            'camera_info_topic': f'/{phone}/camera/camera_info',
            'imu_topic': f'/{phone}/imu',
            'log_level': log_level,
        }.items())]

    if mode == 'go_to_color':
        color = LaunchConfiguration('color').perform(context)
        goal = ['ros2', 'action', 'send_goal', '/rover/go_to_color',
                'rover_interfaces/action/GoToColor', f'{{color: {color}}}', '--feedback']
    elif mode == 'explore':
        duration = float(LaunchConfiguration('duration').perform(context))
        goal = ['ros2', 'action', 'send_goal', '/rover/explore_room',
                'rover_interfaces/action/ExploreRoom', f'{{duration: {duration}}}', '--feedback']
    else:  # idle
        return actions + [LogInfo(msg='mode idle: action servers wait for goals (keys 1-5 / r in rover_teleop)')]

    # give the agent, the phone streams and the IMU calibration time before the goal arrives
    actions.append(TimerAction(period=delay, actions=[
        LogInfo(msg=f'mode {mode}: sending goal'),
        ExecuteProcess(cmd=goal, output='screen', name=f'{mode}_goal')]))
    return actions


def infrastructure(context):
    """micro-ROS Agent + foxglove_bridge, quiet unless verbose:=true."""
    verbose = LaunchConfiguration('verbose').perform(context) == 'true'
    actions = []
    if LaunchConfiguration('agent').perform(context) == 'true':
        actions.append(Node(
            package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
            # agent verbosity: 4 = info (every session/topic), 3 = warnings only
            arguments=['udp4', '--port', LaunchConfiguration('agent_port').perform(context),
                       '-v4' if verbose else '-v3'],
            output='screen'))
    if LaunchConfiguration('foxglove').perform(context) == 'true':
        actions.append(Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            parameters=[{'port': int(LaunchConfiguration('foxglove_port').perform(context))}],
            ros_arguments=['--log-level', 'info' if verbose else 'warn'],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='idle', choices=list(MODES),
                              description='what the robot does after start'),
        DeclareLaunchArgument('color', default_value='green',
                              description='mode go_to_color: red | orange | yellow | green | blue'),
        DeclareLaunchArgument('duration', default_value='120.0', description='mode explore: seconds'),
        DeclareLaunchArgument('goal_delay', default_value='10.0',
                              description='seconds to wait before sending the goal'),
        DeclareLaunchArgument('phone', default_value='asr_android_22',
                              description='node name of the ASR Android app (prefix of its topics)'),
        DeclareLaunchArgument('agent', default_value='true', description='start the micro-ROS Agent'),
        DeclareLaunchArgument('agent_port', default_value='8888', description='UDP port the ESP32 talks to'),
        DeclareLaunchArgument('foxglove', default_value='true', description='start foxglove_bridge'),
        DeclareLaunchArgument('foxglove_port', default_value='8687'),
        DeclareLaunchArgument('verbose', default_value='false',
                              description='true = every node prints INFO logs here (noisy)'),
        OpaqueFunction(function=infrastructure),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='start rover_teleop here (not recommended: keys get lost inside launch)'),
        OpaqueFunction(function=mode_actions),
        LogInfo(msg='Drive / give goals from a SECOND terminal:  ros2 run rover_teleop rover_teleop'),
        Node(package='rover_teleop', executable='rover_teleop', name='rover_teleop', output='screen',
             condition=IfCondition(LaunchConfiguration('teleop'))),
    ])
