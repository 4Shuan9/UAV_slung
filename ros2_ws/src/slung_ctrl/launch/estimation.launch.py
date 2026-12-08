#!/usr/bin/env python3
"""One vision/truth chain with individual observers or observer groups."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ESO_ABLATION = ['eso', 'ta_eso', 'dc_eso', 'peso']
ALL_OBSERVERS = ESO_ABLATION + ['ekf_2', 'ekf_3']
LEGACY_NAMES = {'eso_delay': 'dc_eso', 'ekf2': 'ekf_2', 'ekf3': 'ekf_3'}


def create_nodes(context):
    selected = LaunchConfiguration('estimator').perform(context)
    selected = LEGACY_NAMES.get(selected, selected)
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    vision = LaunchConfiguration('vision_topic').perform(context)
    mode = LaunchConfiguration('input_time_mode').perform(context)
    share = get_package_share_directory('slung_ctrl')
    clock = {'use_sim_time': sim}
    nodes = []
    if sim:
        nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                          name='clock_bridge', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'))
    nodes += [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='pose_bridge', arguments=[
            '/model/payload_ball/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
            '/model/x500_mono_cam_down/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'], output='screen'),
        Node(package='slung_ctrl', executable='swing_truth', parameters=[clock], output='screen'),
        Node(package='slung_ctrl', executable='swing_vision', parameters=[clock], output='screen'),
    ]
    methods = {'all': ALL_OBSERVERS, 'eso_ablation': ESO_ABLATION, 'none': []}.get(selected, [selected])
    for method in methods:
        config = 'dc_eso' if method == 'ta_eso' else method
        params = [os.path.join(share, 'config', config + '.yaml'), clock]
        if method in ['ta_eso', 'dc_eso', 'peso', 'ekf_2', 'ekf_3']:
            params.append({'input_time_mode': mode})
        nodes.append(Node(package='slung_ctrl', executable='swing_' + method, parameters=params,
                          remappings=[('/uav/swing/vision/angle', vision)], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('estimator', default_value='all',
                              choices=ALL_OBSERVERS + ['all', 'eso_ablation', 'none'] + list(LEGACY_NAMES),
                              description='all starts every observer; eso_ablation starts the four ESO variants'),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('vision_topic', default_value='/uav/swing/vision/angle'),
        DeclareLaunchArgument('input_time_mode', default_value='synchronized', choices=['synchronized', 'offset']),
        OpaqueFunction(function=create_nodes),
    ])
