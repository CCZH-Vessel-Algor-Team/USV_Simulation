"""Check SMT reservation and world staging without changing process affinity."""

from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest

from usv_sim_full import gazebo_runtime


@pytest.mark.parametrize('mask,expected', [
    (set(range(8)), '0,1,2,3'),
    ({0, 2, 4, 6}, '0,2'),
    ({0, 1, 2, 3}, ''),
])
def test_reservation_respects_physical_cores_and_inherited_mask(monkeypatch, mask, expected):
    def topology(path):
        cpu = int(Path(path).parents[1].name.removeprefix('cpu'))
        first = cpu - cpu % 2
        return SimpleNamespace(read_text=lambda: f'{first}-{first + 1}')

    calls = []
    monkeypatch.setattr(gazebo_runtime, 'Path', topology)
    monkeypatch.setattr(gazebo_runtime.shutil, 'which', lambda _: '/usr/bin/taskset')
    monkeypatch.setattr(gazebo_runtime.os, 'sched_getaffinity', lambda _: mask)
    monkeypatch.setattr(
        gazebo_runtime.os, 'sched_setaffinity', lambda pid, cpus: calls.append((pid, cpus)),
    )

    assert gazebo_runtime.reserve_gazebo_cpus() == expected
    assert calls == ([(0, mask - set(map(int, expected.split(','))))] if expected else [])


@pytest.mark.parametrize('rate,has_system,stage', [
    ('1.0', True, True), ('0.5', True, False), ('0', True, False), ('1.0', False, False),
])
def test_pacing_preserves_source_sdf_and_custom_worlds(monkeypatch, tmp_path, rate, has_system, stage):
    plugin = tmp_path / 'lib/libUsvRealtimePacer.so'
    plugin.parent.mkdir()
    plugin.touch()
    mesh = tmp_path / 'cloud.dae'
    mesh.touch()
    monkeypatch.setattr(gazebo_runtime, 'get_package_prefix', lambda _: str(tmp_path))
    source = tmp_path / 'scene.sdf'
    physics_system = '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
    system = physics_system if has_system else ''
    original = (
        '<sdf version="1.9"><world name="scene">'
        '<physics name="4ms" type="dart"><max_step_size>0.004</max_step_size>'
        f'<real_time_factor>{rate}</real_time_factor></physics>'
        f'{system}'
        '<model name="model"><link name="link"><visual name="visual"><geometry><mesh>'
        '<uri>cloud.dae</uri></mesh></geometry></visual></link></model></world></sdf>'
    )
    source.write_text(original)

    staged = Path(gazebo_runtime.stage_realtime_world(str(source)))

    assert source.read_text() == original
    if not stage:
        assert staged == source
        return
    assert staged != source
    world = ET.parse(staged).getroot().find('world')
    assert world.get('name') == 'scene'
    assert world.findtext('physics/max_step_size') == '0.004'
    assert world.findtext('physics/real_time_factor') == '0'
    assert world.findtext('.//uri') == str(mesh)
    assert [p.get('filename') for p in world.findall('plugin')] == [
        'gz-sim-physics-system', str(plugin),
    ]
