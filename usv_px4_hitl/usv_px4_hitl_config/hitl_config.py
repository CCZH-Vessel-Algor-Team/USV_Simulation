"""Validate optional HITL propulsion configuration and write its xacro input."""
import os
from pathlib import Path
import re

import yaml


def _defaults_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = Path(get_package_share_directory('usv_px4_hitl')) / 'config/hitl_guard.yaml'
        if candidate.is_file():
            return candidate
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / 'config/hitl_guard.yaml'


def validate_px4_hitl(robot_config):
    """Return validated guard settings, or None when HITL is not requested.

    HITL requires the new guarded plugin and an explicit CUSTOM tilt layout.
    It rejects a legacy thruster bridge rather than silently creating two paths.
    """
    supplied = robot_config.get('px4_hitl')
    if supplied is None:
        return None
    if not isinstance(supplied, dict):
        raise ValueError('robot.px4_hitl must be a mapping')
    unknown = set(supplied) - {'enabled', 'guard'}
    if unknown:
        raise ValueError(f'Unknown px4_hitl settings: {sorted(unknown)}')
    enabled = supplied.get('enabled', False)
    if not isinstance(enabled, bool):
        raise ValueError('px4_hitl.enabled must be a YAML boolean')
    if not enabled:
        return None
    with _defaults_path().open(encoding='utf-8') as stream:
        defaults = yaml.safe_load(stream)
    guard_in = supplied.get('guard', {})
    if not isinstance(guard_in, dict):
        raise ValueError('px4_hitl.guard must be a mapping')
    if set(guard_in) - set(defaults):
        raise ValueError(f'Unknown px4_hitl.guard settings: {sorted(set(guard_in) - set(defaults))}')
    guard = {**defaults, **guard_in}
    bounds = {'ros_domain': (0, 232), 'fcu_system': (1, 255), 'fcu_component': (1, 255),
              'command_timeout_ms': (10, 1000), 'heartbeat_timeout_ms': (100, 5000),
              'sensor_timeout_ms': (10, 1000)}
    for key, (lower, upper) in bounds.items():
        value = guard[key]
        if isinstance(value, bool) or not isinstance(value, int) or not lower <= value <= upper:
            raise ValueError(f'px4_hitl.guard.{key} must be an integer in [{lower}, {upper}]')
    for key in ('mavlink_source', 'sensor_health'):
        value = guard[key]
        if not isinstance(value, str) or not re.fullmatch(
                r'/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*', value):
            raise ValueError(f'px4_hitl.guard.{key} must be an explicit absolute ROS topic')
    if guard['mavlink_source'] == guard['sensor_health']:
        raise ValueError('px4_hitl guard input topics must be distinct')
    devices = robot_config.get('vessel_devices', {})
    if not isinstance(devices, dict) or not devices.get('enabled', False):
        raise ValueError('px4_hitl requires vessel_devices.enabled=true for the boat model')
    if devices.get('thruster_tilt_enabled', False) is not True:
        raise ValueError('px4_hitl requires vessel_devices.thruster_tilt_enabled=true')
    if robot_config.get('thruster_config') != 'CUSTOM':
        raise ValueError('px4_hitl requires thruster_config=CUSTOM')
    if robot_config.get('overrides', {}).get('yaml_thruster_generation', False):
        raise ValueError('px4_hitl cannot use YAML generated thrusters')
    if robot_config.get('thrusters', {}).get('enabled', True) is not False:
        raise ValueError('px4_hitl requires thrusters.enabled=false to avoid a legacy thrust bridge')
    guard['enabled'] = True
    return guard


def write_px4_hitl_config(robot_config, session_dir, urdf_filename):
    """Write a dedicated guard xacro config; return None for ordinary models."""
    guard = validate_px4_hitl(robot_config)
    if guard is None:
        return None
    path = os.path.join(session_dir, f'{os.path.splitext(urdf_filename)[0]}_px4_hitl.yaml')
    with open(path, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(guard, stream, sort_keys=True)
    return path
