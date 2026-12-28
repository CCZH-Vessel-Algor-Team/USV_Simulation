"""M10 外观网格与 xacro 的静态契约测试。

不启动 Gazebo，也不要求源 .3dm 存在；只检查已提交的导出资产和模板结构。
动态漂浮、推进器和导航链仍需实际启动验证。
"""
import json
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
MODEL = PACKAGE / 'description' / 'models' / 'M10-Base'


def test_export_info_matches_committed_scale():
    info = json.loads((MODEL / 'M10_export_info.json').read_text(encoding='utf-8'))
    assert info['target_length_m'] == 10.32
    assert abs(info['output_beam_m'] - 2.86) < 1e-6
    assert abs(info['design_draft_m'] - 0.60) < 1e-6
    assert 2.8 < info['scale_factor'] < 3.0
    assert 5_000 < info['triangle_count'] <= 80_000
    assert info['dae_bytes'] < 10_000_000
    assert info['blender_version'].startswith('5.')
    assert (MODEL / 'M10_lowpoly.blend').stat().st_size > 100_000
    assert len([p for p in info['parts'] if p['link'].endswith('engine_link')]) == 2
    assert all(p['triangles'] < 10_000 for p in info['parts'] if p['link'].endswith('engine_link'))


def test_dae_is_meter_z_up_and_about_ten_metres():
    root = ET.parse(MODEL / 'mesh' / 'M10_body.dae').getroot()
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    unit = root.find('c:asset/c:unit', ns)
    assert unit is not None and unit.get('meter') == '1'
    assert root.findtext('c:asset/c:up_axis', namespaces=ns) == 'Z_UP'

    triangles = root.findall('.//c:triangles', ns)
    assert triangles, 'DAE must contain triangle primitives'
    total = sum(int(tri.get('count', '0')) for tri in triangles)
    assert total == json.loads((MODEL / 'M10_export_info.json').read_text())['body_triangle_count']
    assert total < 40_000  # Lower tower now belongs to the fixed body, total budget unchanged.
    # 材质分组应覆盖船体、上层建筑、玻璃、甲板、五金、桅杆、电子、无人机和号灯。
    materials = {m.get('name') for m in root.findall('.//c:material', ns)}
    assert {'hull', 'M10_glass', 'M10_white', 'M10_metal'} <= materials
    assert 'drone' not in materials


def test_xacro_has_m10_physics_and_no_m5_mesh():
    text = (PACKAGE / 'description' / 'urdf' / 'm10_no_battery.urdf.xacro').read_text(
        encoding='utf-8')
    assert 'M10-Base/mesh/M10_body.dae' in text
    assert 'libSurface.so' in text
    assert '<points_relative_to_link_origin>true' in text
    assert '$(arg cog_x)' in text and '$(arg cog_z)' in text
    assert 'gz-sim-hydrodynamics-system' in text
    assert 'libUSVWind.so' in text
    assert 'wamv_p3d' in text
    assert 'M5_body' not in text
    assert '<collision name="hull_main">' in text
    assert '<collision name="cabin">' in text
    assert 'm10_devices.xacro' in text
    assert 'm10_engine side="left"' in text and 'm10_engine side="right"' in text


def test_standalone_model_points_at_exported_mesh():
    text = (MODEL / 'model.sdf').read_text(encoding='utf-8')
    assert 'model://M10-Base/mesh/M10_body.dae' in text
    assert '<static>true</static>' in text


def test_rhino_quad_is_not_missing_half():
    pytest.importorskip('rhino3dm')
    pytest.importorskip('fast_simplification')
    pytest.importorskip('pymeshfix')
    spec = importlib.util.spec_from_file_location(
        'm10_export_test', PACKAGE / 'tools' / 'm10_3dm_export.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    faces = [(0, 1, 2, 3), (4, 5, 6, 6)]
    assert module._triangulate_faces(faces).tolist() == [
        [0, 1, 2], [0, 2, 3], [4, 5, 6]]
    assert module._triangulate_faces(faces, True).tolist() == [
        [0, 2, 1], [0, 3, 2], [4, 6, 5]]


def test_hull_geometry_matches_fitted_displacement_and_heave_stiffness():
    spec = importlib.util.spec_from_file_location(
        'm10_hydro_test', PACKAGE / 'tools' / 'm10_hydrostatics.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    info = json.loads((MODEL / 'M10_physics.json').read_text())
    actual = module.hydrostatics(MODEL / 'mesh' / 'M10_body.dae')
    assert abs(actual['submerged_volume_m3'] - info['submerged_volume_m3']) < 1e-5
    assert 6 < actual['submerged_volume_m3'] < 8
    import math
    r = info['hull_radius']
    d = -info['buoyancy_point_z']
    length = info['hull_length']
    volume = length * (r*r*math.acos((r-d)/r) - (r-d)*math.sqrt(2*r*d-d*d))
    waterplane = length * 2 * math.sqrt(2*r*d-d*d)
    assert abs(volume*1025 - info['displacement_kg']) < .02
    assert abs(waterplane - info['waterplane_area_m2']) < 1e-5
    assert info['estimated_GM_roll_m'] > .25
    # Surface sample force depth differs from true CB: sample spacing corrects it.
    restoring = waterplane * info['buoyancy_half_beam']**2 + volume * (
        info['buoyancy_point_z'] - info['estimated_total_cog_m'][2])
    expected = actual['waterplane_Ixx_m4'] + volume * (
        actual['center_buoyancy_m'][2] - info['estimated_total_cog_m'][2])
    assert abs(restoring - expected) < 1e-4


def test_redrawn_hull_is_closed_and_has_consistent_winding():
    import numpy as np
    spec = importlib.util.spec_from_file_location(
        'm10_mesh_test', PACKAGE / 'tools' / 'm10_hydrostatics.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    vertices, faces = module.hull_mesh(MODEL / 'mesh' / 'M10_body.dae')
    edges = np.concatenate([faces[:, [0,1]], faces[:, [1,2]], faces[:, [2,0]]])
    _, counts = np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
    assert np.all(counts == 2), 'Every hull edge must have exactly two adjacent faces'
    signed = np.where(edges[:,0] < edges[:,1], 1, -1)
    _, inverse = np.unique(np.sort(edges,axis=1),axis=0,return_inverse=True)
    assert np.all(np.bincount(inverse,weights=signed) == 0)


def test_m10_profile_resolves_and_uses_the_fitted_physics():
    import yaml
    bringup = PACKAGE.parents[1] / 'usv_bringup'
    system_path = bringup / 'config/system/system_sim_m10.yaml'
    profile = yaml.safe_load(system_path.read_text())['launches']
    for entry in profile.values():
        launch_dir=(bringup / 'launch') if entry.get('package','usv_bringup')=='usv_bringup' else (PACKAGE.parents[1] / entry['package'] / 'launch')
        assert (launch_dir / entry['launch']).is_file()
        for value in entry.get('arguments', {}).values():
            if isinstance(value, dict) and 'path' in value:
                assert (system_path.parent / value['path']).is_file()
    cfg = yaml.safe_load((bringup / 'config/simulation/ccs_config_m10.yaml').read_text())['robot_1']
    fit = json.loads((MODEL / 'M10_physics.json').read_text())
    assert cfg['xacro_template'] == 'm10_no_battery.urdf.xacro'
    assert cfg['overrides']['mass'] == fit['mass']
    for name in ('hull_length', 'hull_radius', 'buoyancy_center_x',
                 'buoyancy_half_length', 'buoyancy_half_beam', 'buoyancy_point_z'):
        assert cfg['buoyancy_params'][name] == fit[name]
    assert cfg['draft_params']['point_z'] == -.60
    safety = yaml.safe_load((bringup / 'config/safety/safety_m10.yaml').read_text())
    assert safety['ukc']['static_draft_m'] == .60
    assert safety['ukc']['length_m'] == 10.32
    assert profile['control']['arguments']['params_file']['path'].endswith('control_m10.yaml')
    assert profile['grounding_safety']['arguments']['safety_params_file']['path'].endswith('safety_m10.yaml')
