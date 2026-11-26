# Copyright (c) 2026 AVAI Team, Chair of Software Engineering, Ruhr University Bochum
# SPDX-License-Identifier: MIT
#
# REAL CAR: cone driving with the LiDAR instead of YOLO, without any simulator parts.
#
#   /scan --> lidar_cone_node --> /cones/left, /cones/right --> delaunay_node --> /waypoints
#                 ^ RealSense colour check (long links only)     (guards on)
#   --> controller --/drive--> VESC
#
# Differences to cone_drive_lidar.launch.py (simulation):
#   - no Gazebo, no steering_lag_compensator, no drive_to_cmd_vel (the VESC reads /drive)
#   - camera topics are the RealSense names (<camera_prefix>/color/image_raw,
#     <camera_prefix>/aligned_depth_to_color/image_raw, <camera_prefix>/color/camera_info)
#   - use_sim_time false; speed capped by max_speed (0.8 m/s) for first runs
#   - car geometry and cone size are arguments (laser_x, camera_x, camera_z, cone_*):
#     the defaults are the simulator's values, MEASURE them on the car
#   - track_width (office track 1.15 m) sets the chain seeding in lidar_cone_node and
#     the Delaunay gates: half_track_width = track_width / 2, max_edge = track_width + 0.45
#     (the values that fixed the YOLO run on the car on 2026-11-03)
#
# Started in stages: nothing publishes /drive until the LiDAR is up and
# lidar_cone_node has found cones on both sides.
#   0. (colour_check true)    wait for the camera: a wrong topic name stops here
#   1. lidar_cone_node        when the first /scan arrives (LiDAR driver running)
#   2. planner + controller   when the first /cones/left arrives

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    num = lambda name: float(arg(name))                             # noqa: E731
    controller = arg('controller')
    if controller not in CONTROLLERS:
        # a typo would start no controller and the car would just stand still
        raise RuntimeError(
            f"unknown controller '{controller}': use controller:=pursuit or controller:=pid")
    max_speed = num('max_speed')
    track_width = num('track_width')
    clock = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    prefix = arg('camera_prefix').rstrip('/')
    info_topic = prefix + '/color/camera_info'
    colour = arg('colour_check').lower() == 'true'
    scan_topic = arg('scan_topic')

    planning_pkg = Path(get_package_share_directory('roboracer_planning'))
    params = str(planning_pkg / 'config' / 'planning_params.yaml')
    rviz_cfg = str(planning_pkg / 'rviz' / 'cone_planning_lidar.rviz')

    lidar = Node(package='roboracer_perception', executable='lidar_cone_node',
                 name='lidar_cone_node', output='screen',
                 parameters=[clock, {
                     'scan_topic': scan_topic,
                     'colour_check': colour,
                     'image_topic': prefix + '/color/image_raw',
                     'depth_topic': arg('depth_topic') or prefix + '/aligned_depth_to_color/image_raw',
                     'camera_info_topic': info_topic,
                     'laser_x': num('laser_x'),
                     'camera_x': num('camera_x'),
                     'camera_z': num('camera_z'),
                     'cone_min_width': num('cone_min_width'),
                     'cone_max_width': num('cone_max_width'),
                     'cone_radius': num('cone_radius'),
                     'track_width': track_width,
                 }])

    # Same planner as for the camera, fed with the chains instead of colours.
    delaunay = Node(package='roboracer_planning', executable='delaunay_node',
                    name='delaunay_node', output='screen',
                    parameters=[params, clock, {
                        'blue_topic': '/cones/left',      # left chain  = "blue"
                        'yellow_topic': '/cones/right',   # right chain = "yellow"
                        'camera_forward_offset': 0.0,     # cones are already in base_link
                        'min_x': -0.5,                    # keep the cones beside the car
                        'max_range': 3.5,
                        'half_track_width': track_width / 2.0,
                        'max_edge': track_width + 0.45,
                        'guards': True,                   # corridor + outlier checks
                        'odom_topic': arg('odom_topic'),
                    }])

    if controller == 'pursuit':
        ctrl = Node(package='roboracer_planning', executable='waypoint_pursuit_node',
                    name='waypoint_pursuit_node', output='screen',
                    parameters=[params, clock, {'target_speed': max_speed,
                                                'maximum_speed': max_speed,
                                                'odom_topic': arg('odom_topic')}])
    else:
        ctrl = Node(package='roboracer_planning', executable='centerline_pid_node',
                    name='centerline_pid_node', output='screen',
                    parameters=[params, clock, {'nominal_speed': max_speed}])

    rviz_node = Node(package='rviz2', executable='rviz2', name='rviz2',
                     arguments=['-d', rviz_cfg], parameters=[clock],
                     condition=IfCondition(LaunchConfiguration('rviz')))

    wait_scan = wait_for(scan_topic, 'sensor_msgs/msg/LaserScan', 'wait_for_scan')
    wait_cones = wait_for('/cones/left', 'geometry_msgs/msg/PoseArray', 'wait_for_cones')
    stage1 = [
        LogInfo(msg=f'[car, LiDAR] {controller}, max {max_speed} m/s, track width {track_width} m, '
                    f'colour check {"on" if colour else "OFF (LiDAR only)"}; waiting for {scan_topic} ...'),
        wait_scan,
        then(wait_scan, '[stage 1] LiDAR is up: starting lidar_cone_node; waiting for cones...',
             [lidar, wait_cones]),
    ]
    if colour:
        # With the colour check on, a wrong camera topic must stop the start,
        # not silently drive LiDAR only: wait for the camera first.
        wait_camera = wait_for(info_topic, 'sensor_msgs/msg/CameraInfo', 'wait_for_camera')
        stage1 = [LogInfo(msg=f'[car, LiDAR] colour check on: waiting for the camera on {info_topic} ...'),
                  wait_camera,
                  then(wait_camera, '[stage 0] camera is up', stage1)]

    return stage1 + [
        then(wait_cones, '[stage 2] cones found: starting planner + controller (/drive)',
             [delaunay, ctrl, rviz_node]),
    ]


def generate_launch_description():
    a = DeclareLaunchArgument
    return LaunchDescription([
        a('controller', default_value='pursuit',
          description="Controller: 'pursuit' (recommended) or 'pid'."),
        a('max_speed', default_value='0.8', description='Speed cap [m/s]; Gazebo: 2.5 checked, no contact.'),
        a('track_width', default_value='1.15', description='Track width [m] (office track 1.15).'),
        a('scan_topic', default_value='/scan', description='LiDAR topic.'),
        a('odom_topic', default_value='/odom', description='VESC odometry.'),
        a('camera_prefix', default_value='/camera/realsense2_camera',
          description='RealSense topic prefix (check: ros2 topic list).'),
        a('depth_topic', default_value='',
          description='Depth image; empty = <camera_prefix>/aligned_depth_to_color/image_raw.'),
        a('colour_check', default_value='true',
          description='Camera colour check for long chain links (false = LiDAR only).'),
        a('laser_x', default_value='0.37', description='LiDAR ahead of base_link [m]: MEASURE.'),
        a('camera_x', default_value='0.37', description='Camera ahead of base_link [m]: MEASURE.'),
        a('camera_z', default_value='0.125', description='Camera height above base_link [m]: MEASURE.'),
        a('cone_min_width', default_value='0.02', description='Cone width at scan height, min [m].'),
        a('cone_max_width', default_value='0.15', description='Cone width at scan height, max [m].'),
        a('cone_radius', default_value='0.05', description='Cluster surface -> cone centre [m].'),
        a('use_sim_time', default_value='false',
          description='false on the car; true only for testing against Gazebo.'),
        a('rviz', default_value='false', description='Start RViz.'),
        OpaqueFunction(function=build),
    ])
