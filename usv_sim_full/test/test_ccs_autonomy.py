"""Verify the real CCS RViz source and the parent-to-navigation contract."""
import copy
import importlib.util
from pathlib import Path
import tempfile
import pytest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
import yaml
from usv_sim_full.autonomy_rviz import configure_autonomy_panel

ROOT = Path(__file__).resolve().parents[1]


def load_ccs():
    path = ROOT / 'launch/CCS_Certified_Simulation_Environment.launch.py'
    spec = importlib.util.spec_from_file_location('ccs_autonomy_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_real_three_sensor_template_keeps_displays_and_adds_managed_controls():
    original = yaml.safe_load((ROOT / 'rviz/three_vision_one_mmwave.rviz').read_text())
    before = copy.deepcopy(original)
    result = configure_autonomy_panel(original, 'test_boat')
    assert original == before
    displays = result['Visualization Manager']['Displays']
    previews = {'Draft Route (waypoints, not planned)', 'HOLD Region (inner / outer)'}
    base = [d for d in original['Visualization Manager']['Displays'] if d.get('Name') not in previews]
    assert displays[:len(base)] == base
    managed = {d['Name']: d for d in displays[len(base):]}
    planning = managed['靠离泊规划障碍（规划输入）']
    assert planning['Enabled'] is True and planning['Value'] is True
    assert planning['Topic']['Value'] == '/test_boat/docking/planning_map'
    assert planning['Topic']['Durability Policy'] == 'Transient Local'
    assert planning['Color Scheme'] == 'costmap'
    assert managed['靠离泊雷达障碍（感知对照）']['Enabled'] is False
    assert managed['靠离泊雷达障碍（感知对照）']['Topic']['Value'] == '/test_boat/docking/perception_map'
    for name, topic in (('靠泊规划路径', '/test_boat/docking/path'),
                        ('靠泊参考轨迹', '/test_boat/docking/trajectory'),
                        ('离泊规划路径', '/test_boat/undocking/path'),
                        ('离泊参考轨迹', '/test_boat/undocking/trajectory')):
        assert managed[name]['Class'] == 'rviz_default_plugins/Path'
        assert managed[name]['Topic']['Value'] == topic
        assert managed[name]['Topic']['Durability Policy'] == 'Transient Local'
    assert displays[-2]['Class'] == 'rviz_default_plugins/MarkerArray'
    assert displays[-2]['Enabled'] is True
    assert displays[-2]['Topic']['Value'] == '/test_boat/autonomy/draft_route'
    assert displays[-2]['Topic']['Durability Policy'] == 'Transient Local'
    assert displays[-1]['Class'] == 'rviz_default_plugins/MarkerArray'
    assert displays[-1]['Topic']['Value'] == '/test_boat/autonomy/hold_region'
    assert displays[-1]['Topic']['Durability Policy'] == 'Transient Local'
    panels = result['Panels']
    panel = next(p for p in panels if p['Class'] == 'nav2_rviz_plugins/USV Autonomy')
    assert panel['Namespace'] == 'test_boat' and panel['Simulation Tests']
    assert not panel['Simulation Authority']
    legacy = next(p for p in panels if p['Class'] == 'nav2_rviz_plugins/Navigation 2')
    assert legacy['Managed Task'] is True and legacy['Namespace'] == 'test_boat'
    for original_panel in original['Panels']:
        retained = next(p for p in panels if p['Class'] == original_panel['Class'])
        assert all(retained.get(k) == v for k, v in original_panel.items())
    tools = result['Visualization Manager']['Tools']
    assert {'Class': 'nav2_rviz_plugins/USV Goal', 'Topic': '/test_boat/autonomy/goal_pose'} in tools
    assert all(t in tools for t in original['Visualization Manager']['Tools'])
    assert result['Window Geometry'] == original['Window Geometry']
    assert result['Visualization Manager']['Views'] == original['Visualization Manager']['Views']


def test_rviz_generation_is_idempotent_and_can_hide_simulation_controls():
    original = yaml.safe_load((ROOT / 'rviz/three_vision_one_mmwave.rviz').read_text())
    result = configure_autonomy_panel(original, 'usv_1', False)
    assert configure_autonomy_panel(result, 'usv_1', False) == result
    assert next(p for p in result['Panels'] if p['Class'] == 'nav2_rviz_plugins/USV Autonomy')['Simulation Tests'] is False
    result['Window Geometry']['QMainWindow State'] = 'saved-user-layout'
    assert configure_autonomy_panel(result, 'usv_1', False)['Window Geometry']['QMainWindow State'] == 'saved-user-layout'


@pytest.mark.parametrize('namespace', ['', '/test_boat/', 'fleet/boat'])
def test_route_preview_topic_follows_namespace_without_duplicate_displays(namespace):
    original = yaml.safe_load((ROOT / 'rviz/three_vision_one_mmwave.rviz').read_text())
    result = configure_autonomy_panel(original, namespace)
    prefix = '/' + namespace.strip('/') if namespace.strip('/') else ''
    for name in ('draft_route', 'hold_region'):
        topic = prefix + '/autonomy/' + name
        matches = [d for d in result['Visualization Manager']['Displays']
                   if d.get('Topic', {}).get('Value') == topic]
        assert len(matches) == 1
        assert matches[0]['Topic']['Depth'] == 1
        assert matches[0]['Topic']['Reliability Policy'] == 'Reliable'
    assert configure_autonomy_panel(result, namespace) == result


@pytest.mark.parametrize('stand_on', ['false', 'true'])
@pytest.mark.parametrize('source,tests', [('cc_state', 'false'), ('cc_state', 'true'), ('simulation', 'true')])
def test_ccs_actual_include_wires_v2_namespace_rviz_and_watchdog_frequency(tmp_path, monkeypatch, stand_on, source, tests):
    module = load_ccs()
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    real_temporary = tempfile.NamedTemporaryFile
    monkeypatch.setattr(module.tempfile, 'NamedTemporaryFile', lambda **kw: real_temporary(dir=tmp_path, **kw))
    context = LaunchContext()
    context.launch_configurations.update({
        'autonomy_v2': 'true', 'enable_autonomy_test_controls': tests,
        'authority_source': source,
        'nav2_namespace': 'test_boat', 'config_path': 'unused-explicit-namespace.yaml',
        'rviz_config_path': str(ROOT / 'rviz/three_vision_one_mmwave.rviz'),
        'use_sim_time': 'true', 'nav2_min_wait_sec': '8.0',
        'nav2_readiness_timeout_sec': '180.0', 'enable_nav2': 'true',
        'monitor_publish_frequency': '5.0',
        'left_crossing_stand_on': stand_on,
        'ccs_session_root': str(tmp_path / 'sessions'),
    })
    actions = module._ccs_base_bringup(context)
    include = next(a for a in actions if isinstance(a, IncludeLaunchDescription))
    arguments = dict(include.launch_arguments)
    assert arguments['autonomy_v2'] == 'true'
    assert arguments['enable_autonomy_test_controls'] == tests
    assert arguments['authority_source'] == source
    assert arguments['fcu_state_topic'] == '/usv1/cc/state'
    assert arguments['fcu_state_clock'] == 'system'
    assert arguments['nav2_namespace'] == 'test_boat'
    assert arguments['monitor_publish_frequency'] == '5.0'
    assert arguments['left_crossing_stand_on'] == stand_on
    assert arguments['use_static_map_odom_tf'] == 'false'
    database = Path(arguments['autonomy_database'])
    checkpoint = Path(arguments['autonomy_rules_checkpoint'])
    assert database.parent == checkpoint.parent
    assert database.parent.name == 'test_boat'
    assert database.parent.parent.parent == tmp_path / 'sessions'
    assert not database.exists() and not checkpoint.exists()
    loaded = yaml.safe_load(Path(arguments['rviz_config_path']).read_text())
    assert next(p for p in loaded['Panels'] if p['Class'] == 'nav2_rviz_plugins/USV Autonomy')['Namespace'] == 'test_boat'
    panel = next(p for p in loaded['Panels'] if p['Class'] == 'nav2_rviz_plugins/USV Autonomy')
    assert panel['Simulation Tests'] == (tests == 'true')
    assert panel['Simulation Authority'] == (source == 'simulation' and tests == 'true')


def test_ccs_default_entry_selects_v2_and_the_existing_sensor_template(monkeypatch):
    module = load_ccs()
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    called = []
    def base(context):
        called.append(context)
        return []
    monkeypatch.setattr(module, '_ccs_base_bringup', base)
    description = module.generate_launch_description()
    arguments = {a.name: a for a in description.entities if isinstance(a, DeclareLaunchArgument)}
    context = LaunchContext()
    for name in ('autonomy_v2', 'enable_autonomy_test_controls', 'authority_source',
                 'fcu_state_topic', 'fcu_state_clock', 'monitor_publish_frequency', 'rviz_config_path'):
        arguments[name].execute(context)
    assert context.launch_configurations['autonomy_v2'] == 'true'
    assert context.launch_configurations['enable_autonomy_test_controls'] == 'true'
    assert context.launch_configurations['authority_source'] == 'cc_state'
    assert context.launch_configurations['fcu_state_topic'] == '/usv1/cc/state'
    assert context.launch_configurations['monitor_publish_frequency'] == '5.0'
    assert context.launch_configurations['rviz_config_path'] == str(ROOT / 'rviz/three_vision_one_mmwave.rviz')
    next(a for a in description.entities if isinstance(a, OpaqueFunction)).execute(context)
    assert called == [context]
