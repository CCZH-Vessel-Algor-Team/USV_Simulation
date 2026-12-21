"""HITL config is optional and cannot coexist with a legacy thrust bridge."""
from copy import deepcopy

import pytest

from usv_px4_hitl_config.hitl_config import validate_px4_hitl, write_px4_hitl_config


def configured():
    return {
        'xacro_template': 'wamv_no_battery.urdf.xacro',
        'thruster_config': 'CUSTOM',
        'thrusters': {'enabled': False},
        'vessel_devices': {'enabled': True, 'thruster_tilt_enabled': True},
        'px4_hitl': {
            'enabled': True,
            'guard': {
                'ros_domain': 62,
                'mavlink_source': '/hitl_io/mavlink/source',
                'sensor_health': '/hitl_io/sensor_health',
            },
        },
    }


def test_ordinary_robot_has_no_hitl_config(tmp_path):
    robot = configured()
    robot.pop('px4_hitl')
    assert validate_px4_hitl(robot) is None
    assert write_px4_hitl_config(robot, str(tmp_path), 'robot.urdf') is None
    assert not list(tmp_path.iterdir())


def test_explicit_guard_is_written_with_defaults(tmp_path):
    path = write_px4_hitl_config(configured(), str(tmp_path), 'robot.urdf')
    import yaml
    guard = yaml.safe_load(open(path, encoding='utf-8'))
    assert guard['enabled'] is True
    assert guard['ros_domain'] == 62
    assert guard['command_timeout_ms'] == 200
    assert guard['heartbeat_timeout_ms'] == 1500
    assert guard['mavlink_source'] == '/hitl_io/mavlink/source'


@pytest.mark.parametrize('change, message', [
    (lambda r: r['px4_hitl'].update(enabled='yes'), 'boolean'),
    (lambda r: r['px4_hitl'].update(extra=1), 'Unknown px4_hitl'),
    (lambda r: r['px4_hitl']['guard'].update(ros_domain=True), 'ros_domain'),
    (lambda r: r['px4_hitl']['guard'].update(ros_domain=233), 'ros_domain'),
    (lambda r: r['px4_hitl']['guard'].update(command_timeout_ms=0), 'command_timeout_ms'),
    (lambda r: r['px4_hitl']['guard'].update(mavlink_source='relative'), 'mavlink_source'),
    (lambda r: r['px4_hitl']['guard'].update(sensor_health='/same', mavlink_source='/same'),
     'distinct'),
    (lambda r: r['px4_hitl']['guard'].pop('sensor_health'), 'sensor_health'),
    (lambda r: r['vessel_devices'].update(thruster_tilt_enabled=False), 'tilt'),
    (lambda r: r['thrusters'].update(enabled=True), 'legacy thrust bridge'),
    (lambda r: r.update(thruster_config='H'), 'CUSTOM'),
])
def test_invalid_or_unsafe_configuration_fails_closed(change, message):
    robot = configured()
    change(robot)
    with pytest.raises(ValueError, match=message):
        validate_px4_hitl(robot)


def test_disabled_hitl_is_ignored_for_ordinary_boat():
    robot = configured()
    robot['px4_hitl'] = {'enabled': False}
    assert validate_px4_hitl(robot) is None
