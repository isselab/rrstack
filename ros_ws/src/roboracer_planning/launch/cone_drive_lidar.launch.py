# Copyright (c) 2026 AVAI Team, Chair of Software Engineering, Ruhr University Bochum
# SPDX-License-Identifier: MIT
#
# SIMULATION: cone driving with the LiDAR instead of YOLO.
#
#   /scan --> lidar_cone_node --> /cones/left, /cones/right --> delaunay_node --> /waypoints
#                 ^ camera colour check (long links only)        (guards on)
#   --> controller --/drive--> steering_lag_compensator --> drive_to_cmd_vel --> Gazebo
#
# Gazebo-tested: 2.5 m/s cap, 1.72 m/s average, no cone contact (closest gap 0.17 m); YOLO pipeline: 1.03 m/s.
# Started in stages, each when the previous one is ready (no timers):
#   1. Gazebo + car       (car spawns once /clock runs)
#   2. pipeline           when the first /scan arrives
#   3. RViz               when the first /waypoints arrives

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = ('pursuit', 'pid')


def wait_for(topic, msg_type, name):
    """Process that exits as soon as the first message on `topic` arrives."""
    return ExecuteProcess(cmd=['ros2', 'topic', 'echo', '--once', topic, msg_type],
                          name=name, output='log')


def then(waiter, message, actions):
    """Start `actions` when `waiter` exits."""
    return RegisterEventHandler(OnProcessExit(
        target_action=waiter, on_exit=[LogInfo(msg=message)] + actions))


def build(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)   # noqa: E731
    controller = arg('controller')
    if controller not in CONTROLLERS:
        # a typo would start no controller and the car would just stand still
        raise RuntimeError(
            f"unknown controller '{controller}': use controller:=pursuit or controller:=pid")
    max_speed = float(arg('max_speed'))
    sim_time = {'use_sim_time': True}

    gazebo_pkg = Path(get_package_share_directory('roboracer_gazebo'))
    planning_pkg = Path(get_package_share_directory('roboracer_planning'))
    params = str(planning_pkg / 'config' / 'planning_params.yaml')
    rviz_cfg = str(planning_pkg / 'rviz' / 'cone_planning_lidar.rviz')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_pkg / 'launch' / 'gazebo.launch.py')),
        launch_arguments={k: arg(k) for k in ('world', 'gui', 'x', 'y', 'z', 'yaw')}.items(),
    )

    lidar = Node(package='roboracer_perception', executable='lidar_cone_node',
                 name='lidar_cone_node', output='screen',
                 parameters=[sim_time, {'colour_check': arg('colour_check').lower() == 'true'}])

    # Same planner as for the camera, fed with the chains instead of colours.
    delaunay = Node(package='roboracer_planning', executable='delaunay_node',
                    name='delaunay_node', output='screen',
                    parameters=[params, sim_time, {
                        'blue_topic': '/cones/left',      # left chain  = "blue"
                        'yellow_topic': '/cones/right',   # right chain = "yellow"
                        'camera_forward_offset': 0.0,     # cones are already in base_link
                        'min_x': -0.5,                    # keep the cones beside the car
                        'max_range': 3.5,
                        'guards': True,                   # corridor + outlier checks
                    }])

    # optional tuning (empty = planning_params.yaml)
    pursuit_tuning = {k: float(arg(a)) for k, a in (('curvature_speed_gain', 'curve_gain'),
                                                    ('lookahead_distance', 'lookahead')) if arg(a)}
    if controller == 'pursuit':
        ctrl = Node(package='roboracer_planning', executable='waypoint_pursuit_node',
                    name='waypoint_pursuit_node', output='screen',
                    parameters=[params, sim_time, pursuit_tuning, {'target_speed': max_speed,
                                                                   'maximum_speed': max_speed}])
    else:
        ctrl = Node(package='roboracer_planning', executable='centerline_pid_node',
                    name='centerline_pid_node', output='screen',
                    parameters=[params, sim_time, {'nominal_speed': max_speed}])

    # Simulation only: Ignition's steering lag, then /drive_sim -> /cmd_vel.
    lag_comp = Node(package='roboracer_drive_to_cmd_vel', executable='steering_lag_compensator',
                    name='steering_lag_compensator', output='screen', parameters=[sim_time])
    bridge = Node(package='roboracer_drive_to_cmd_vel', executable='drive_to_cmd_vel',
                  name='drive_to_cmd_vel', output='screen',
                  parameters=[sim_time, {'drive_topic': '/drive_sim'}])

    rviz_node = Node(package='rviz2', executable='rviz2', name='rviz2',
                     arguments=['-d', rviz_cfg], parameters=[sim_time],
                     condition=IfCondition(LaunchConfiguration('rviz')))

    wait_scan = wait_for('/scan', 'sensor_msgs/msg/LaserScan', 'wait_for_scan')
    wait_wp = wait_for('/waypoints', 'geometry_msgs/msg/PoseArray', 'wait_for_waypoints')

    return [
        gazebo,
        LogInfo(msg=f'[stage 1] Gazebo starting ({controller}, max {max_speed} m/s); waiting for /scan...'),
        wait_scan,
        then(wait_scan, '[stage 2] LiDAR is up: starting cone chains, planner, controller',
             [lidar, delaunay, ctrl, lag_comp, bridge, wait_wp]),
        then(wait_wp, '[stage 3] waypoints flowing: starting RViz', [rviz_node]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='pursuit',
                              description="Controller: 'pursuit' (recommended) or 'pid'."),
        DeclareLaunchArgument('max_speed', default_value='2.5',
                              description='Speed cap [m/s]; Gazebo: 2.5 checked, no contact.'),
        DeclareLaunchArgument('curve_gain', default_value='',
                              description='Pursuit: slow-down in curves (empty = yaml, 3.0).'),
        DeclareLaunchArgument('lookahead', default_value='',
                              description='Pursuit: lookahead distance [m] (empty = yaml, 1.8).'),
        DeclareLaunchArgument('colour_check', default_value='true',
                              description='Camera colour check for long chain links.'),
        DeclareLaunchArgument('world', default_value='cones',
                              description="World: 'cones', 'walls' or a .world path."),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI.'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz.'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x.'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y.'),
        DeclareLaunchArgument('z', default_value='0.1', description='Spawn z.'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw.'),
        OpaqueFunction(function=build),
    ])
