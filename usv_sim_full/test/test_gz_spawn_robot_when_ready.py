"""Model confirmation and finite spawner lifecycle; no Gazebo or hardware is started."""
import os
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


pytest.importorskip('rclpy')
Empty = pytest.importorskip('gz.msgs10.empty_pb2').Empty
Scene = pytest.importorskip('gz.msgs10.scene_pb2').Scene

from usv_sim_full.scripts import gz_spawn_robot_when_ready as spawn


@pytest.mark.parametrize('ok, root_names, nested_names, expected', [
    (True, ['CCS Offshore PV Farm', 'usv_1'], [], True),
    (True, ['usv_10'], ['usv_1'], False),
    (False, ['usv_1'], [], None),
    (True, [], [], False),
])
def test_exact_root_model_from_selected_scene(ok, root_names, nested_names, expected):
    msg = Scene()
    for name in root_names:
        msg.model.add(name=name)
    for name in nested_names:
        msg.model[0].model.add(name=name)
    node = Mock()
    node.request.return_value = (ok, msg)
    assert spawn._scene_has_root_model(node, 'ccs_open_water_crop', 'usv_1') is expected
    node.request.assert_called_once_with('/world/ccs_open_water_crop/scene/info', Empty(), Empty,
                                        Scene, 2000)


@pytest.fixture
def spawner(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(spawn.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(spawn.rclpy, 'shutdown', Mock(
        side_effect=AssertionError('callbacks must not shut down their own executor')))
    logger = Mock()
    node = SimpleNamespace(
        _world='ccs_open_water_crop', _entity='usv_1', _sdf_file='/not-read/model.urdf',
        _spawned=False, _failed=False, _create_accepted=False,
        _t0=now[0], _timeout=120.0, _create_timeout_ms=120000,
        _clock_count=0, _max_sim_t=0.0, _world_svc_ok=True,
        _spawn_attempts=0, _max_attempts=1, _retry_delay=3.0,
        _ready_at=None, _stagger=0.0, _min_sim_t=0.01, _next_spawn_at=None,
        _timer=Mock(), get_logger=lambda: logger,
        get_parameter=lambda _: SimpleNamespace(value=0.0),
        _world_create_service_ready=Mock(return_value=True),
        _sim_clock_ready=Mock(return_value=True),
        _model_exists_in_world=Mock(return_value=False),
    )
    node._schedule_retry = lambda detail: spawn.GzSpawnRobotWhenReady._schedule_retry(node, detail)
    node._spawn_entity = Mock(
        side_effect=lambda: spawn.GzSpawnRobotWhenReady._spawn_entity(node))
    monkeypatch.setattr(spawn.subprocess, 'run', Mock(return_value=SimpleNamespace(
        returncode=0, stdout='data: true\n', stderr='')))
    return node, now, logger


def test_accepted_create_waits_for_inventory_without_respawning(spawner):
    node, now, logger = spawner
    # The synchronous create response precedes SceneBroadcaster's PostUpdate.
    node._model_exists_in_world.side_effect = [False, False, None, True]
    for _ in range(4):
        spawn.GzSpawnRobotWhenReady._poll(node)
        now[0] += 0.5
    assert node._create_accepted and node._spawned and not node._failed
    assert node._spawn_attempts == 1
    node._spawn_entity.assert_called_once()
    node._timer.cancel.assert_called_once()
    logger.warn.assert_not_called()


def test_unavailable_inventory_never_causes_blind_create(spawner):
    node, _, _ = spawner
    node._model_exists_in_world.return_value = None
    spawn.GzSpawnRobotWhenReady._poll(node)
    node._spawn_entity.assert_not_called()
    assert not node._spawned and not node._failed


@pytest.mark.parametrize('returncode,output,expected', [
    (0, 'Available models:\n - usv_1\n', True),
    (0, 'Available models:\n - usv_10\n', False),
    (0, 'No models in world [ccs_open_water_crop]\n', False),
    (0, 'Service call timed out\n', None),
    (1, 'Available models:\n - usv_1\n', None),
])
def test_cli_fallback_distinguishes_empty_world_from_unavailable_inventory(
        spawner, monkeypatch, returncode, output, expected):
    node, _, _ = spawner
    node._gz_transport = None
    monkeypatch.setattr(spawn.subprocess, 'run', Mock(return_value=SimpleNamespace(
        returncode=returncode, stdout=output, stderr='')))
    assert spawn.GzSpawnRobotWhenReady._model_exists_in_world(node) is expected


def test_accepted_but_unconfirmed_model_times_out_without_success(spawner):
    node, now, logger = spawner
    spawn.GzSpawnRobotWhenReady._poll(node)
    assert node._create_accepted
    now[0] += node._timeout + 1
    spawn.GzSpawnRobotWhenReady._poll(node)
    assert node._failed and not node._spawned
    node._spawn_entity.assert_called_once()
    node._timer.cancel.assert_called_once()
    assert 'model_confirmed=False' in logger.error.call_args.args[0]


def test_exhausted_create_failure_finishes_without_callback_shutdown(spawner, monkeypatch):
    node, _, _ = spawner
    monkeypatch.setattr(spawn.subprocess, 'run', Mock(return_value=SimpleNamespace(
        returncode=0, stdout='data: false\n', stderr='')))
    spawn.GzSpawnRobotWhenReady._poll(node)
    assert node._failed and not node._spawned and not node._create_accepted
    node._timer.cancel.assert_called_once()


@pytest.mark.parametrize('success', [True, False])
def test_main_exits_without_waiting_for_its_own_timer_callback(success):
    # A real Humble executor reproduces the old callback shutdown deadlock.
    # The synthetic inventory / rejection starts no Gazebo and no FCU.
    script = f"""
from usv_sim_full.scripts import gz_spawn_robot_when_ready as spawn
cls = spawn.GzSpawnRobotWhenReady
cls._world_create_service_ready = lambda self: True
cls._sim_clock_ready = lambda self: True
cls._model_exists_in_world = lambda self: {success!r}
spawn.subprocess.run = lambda *args, **kwargs: type('Result', (), {{
    'returncode': 0, 'stdout': 'data: false', 'stderr': ''}})()
spawn.main(['--ros-args', '-p', 'world_name:=test', '-p', 'entity_name:=usv_1',
            '-p', 'sdf_file:=/not-read/model.urdf', '-p', 'poll_period_sec:=0.1',
            '-p', 'max_spawn_attempts:=1'])
"""
    env = dict(os.environ, ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='1',
               GZ_PARTITION=f'spawn_unit_{os.getpid()}')
    result = subprocess.run(
        [sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=8)
    assert result.returncode == (0 if success else 1), result.stdout + result.stderr
