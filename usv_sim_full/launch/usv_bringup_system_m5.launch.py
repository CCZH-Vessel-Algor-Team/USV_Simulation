"""M5 CFD planar model, full-stack default entry (delivered in-repo).

Includes the unmodified usv_bringup system entrypoint with this package's
config/system/m5_sim.yaml profile: the company module composition on the
M5 dynamics layer (m5.urdf.xacro robot, power-channel thrusters, power-mode
cmd_vel_to_thruster). The ordinary bringup entrypoint is unchanged.

Requires a compatible usv_bringup and its dependencies to be installed;
this package only contributes the model, template wiring and the profile.
"""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from usv_bringup.launch_utils import include_launch


def _absolute_paths(value, directory):
    """Resolve the system profile's explicit path objects before materializing it.

    :param value: Parsed profile value.
    :param directory: Original profile directory.
    :return: Profile value with absolute path objects.
    """
    if isinstance(value, dict):
        if set(value) == {'path'}:
            path = os.path.expanduser(value['path'])
            return {'path': os.path.abspath(os.path.join(directory, path))}
        return {key: _absolute_paths(item, directory) for key, item in value.items()}
    if isinstance(value, list):
        return [_absolute_paths(item, directory) for item in value]
    return value


def _system(context):
    """Select legacy dynamics or compose the CFD profile from the same sensor rig.

    :param context: ROS launch context.
    :return: Included system entrypoint.
    """
    share = get_package_share_directory('usv_sim_full')
    profile_path = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('system_config_file').perform(context)))
    mode = LaunchConfiguration('dynamics_model').perform(context)
    if mode not in ('identified', 'cfd_0to3_v01', 'cfd_0to3_v02'):
        raise RuntimeError('Unknown M5 dynamics_model: ' + mode)
    is_cfd = mode in ('cfd_0to3_v01', 'cfd_0to3_v02')
    with open(profile_path, encoding='utf-8') as stream:
        profile = _absolute_paths(yaml.safe_load(stream), os.path.dirname(profile_path))
    simulation = profile['launches']['simulation']['arguments']
    scene_path = simulation['config_path']
    if isinstance(scene_path, dict):
        scene_path = scene_path['path']
    if not os.path.isabs(scene_path):
        scene_path = os.path.join(os.path.dirname(profile_path), scene_path)
    with open(scene_path, encoding='utf-8') as stream:
        scene = yaml.safe_load(stream)
    robot = scene['robot_1']
    if robot.get('xacro_template') != 'm5.urdf.xacro':
        raise RuntimeError('M5 dynamics require the M5 robot template')
    if is_cfd:
        parameters_path = LaunchConfiguration('cfd_params_file').perform(context)
        if not parameters_path:
            parameters_path = os.path.join(share, 'config',
                'm5_cfd_0to3_v02.yaml' if mode == 'cfd_0to3_v02' else 'm5_cfd_0to3.yaml')
        with open(parameters_path, encoding='utf-8') as stream:
            parameters = yaml.safe_load(stream)
        robot.setdefault('overrides', {}).update(parameters['model_overrides'])
    robot.setdefault('overrides', {})['dynamics_model'] = mode
    # Preserve source-file-relative intrinsics when the scene is copied.
    scene['sensor_config_path'] = os.path.abspath(os.path.join(
        os.path.dirname(scene_path), scene['sensor_config_path']))
    directory = tempfile.mkdtemp(prefix='m5_' + mode + '_')
    scene_copy = os.path.join(directory, 'scene.yaml')
    profile_path = os.path.join(directory, 'system.yaml')
    with open(scene_copy, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(scene, stream, sort_keys=False)
    simulation['config_path'] = scene_copy
    control = 'm5_cfd_0to3_control.yaml' if is_cfd else 'm5_control.yaml'
    profile['launches']['control'].setdefault('arguments', {})['params_file'] = {
        'path': os.path.join(share, 'config', control)}
    navigation = profile['launches']['navigation'].setdefault('arguments', {})
    nav_path = navigation.get('nav2_overrides_file', '')
    if isinstance(nav_path, dict):
        nav_path = nav_path['path']
    # Switch only the stock M5 profile. Explicit custom navigation profiles
    # remain authoritative, and identified keeps its original limits.
    if (is_cfd and nav_path == os.path.join(
            share, 'config', 'm5_nav_overrides.yaml')):
        navigation['nav2_overrides_file'] = {
            'path': os.path.join(share, 'config', 'm5_cfd_0to3_nav_overrides.yaml')}
    with open(profile_path, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(profile, stream, sort_keys=False)
    return [include_launch('usv_bringup', 'system.launch.py', {
        'system_config_file': profile_path,
        'gz_headless': LaunchConfiguration('gz_headless'),
        'launch_rviz': LaunchConfiguration('launch_rviz'),
        'fastdds_profile_file': LaunchConfiguration('fastdds_profile_file'),
    })]


def generate_launch_description():
    """Include the ordinary system entrypoint with an explicit M5 profile.

    :return: M5-specific system launch description.
    """
    share = get_package_share_directory('usv_sim_full')
    profile = os.path.join(share, 'config', 'system', 'm5_sim.yaml')
    arguments = [
        DeclareLaunchArgument(
            'system_config_file', default_value=profile,
            description='系统模块 profile；默认使用随包安装的 M5 配置。'),
        DeclareLaunchArgument(
            'dynamics_model', default_value='cfd_0to3_v02',
            choices=['identified', 'cfd_0to3_v01', 'cfd_0to3_v02'],
            description='平面动力学；默认CFD v0.2，v0.1及identified可显式选择。'),
        DeclareLaunchArgument(
            'cfd_params_file', default_value='',
            description='CFD参数；空值按模型版本选择随包配置，非空值显式覆盖。'),
        DeclareLaunchArgument(
            'gz_headless', default_value='',
            description='覆盖 Gazebo 无界面开关；空值沿用 m5_sim.yaml（false）。'),
        DeclareLaunchArgument(
            'launch_rviz', default_value='',
            description='覆盖 RViz 开关；空值沿用场景配置。'),
        DeclareLaunchArgument(
            'fastdds_profile_file', default_value='',
            description='空值保留调用方 DDS 环境（容器已验证的 UDPv4 配置）。'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_system)])
