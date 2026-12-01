"""Placement reads collision geometry, not navigation pixels or render-batch AABBs."""
import json
import math
from pathlib import Path
from textwrap import dedent

import numpy as np
import pytest

from usv_sim_full.dynamic_ship_catalog import ShipCatalog
from usv_sim_full.spawn_scene import StaticSpawnScene, TriangleMesh, resource_paths


PACKAGE = Path(__file__).resolve().parents[1]
BOAT = (np.array([-2., -1., -1.]), np.array([2., 1., 2.]))


def cube(center=(0., 0., 0.), size=(2., 2., 2.)):
    vertices = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                         [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], dtype=float)
    vertices = vertices*np.array(size)/2+center
    indices = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                        [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                        [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    return vertices[indices]


def write_obj(path, triangles):
    path.write_text(''.join('v '+' '.join(map(str, v))+'\n' for v in triangles.reshape(-1, 3))+
                    ''.join(f'f {i+1} {i+2} {i+3}\n' for i in range(0, len(triangles)*3, 3)))


def scene(tmp_path, body):
    path = tmp_path/'world.sdf'
    path.write_text('<sdf version="1.9"><world name="test">'+body+'</world></sdf>')
    return StaticSpawnScene(path, expected_world='test')


def model(geometry, pose='0 0 0 0 0 0', static='true'):
    return f'''<model name="facility"><static>{static}</static>
      <pose>{pose}</pose><link name="structure"><collision name="physical">
      <geometry>{geometry}</geometry></collision></link></model>'''


def test_nested_includes_compose_model_link_collision_and_override_source_pose(tmp_path):
    asset = tmp_path/'models/platform'
    asset.mkdir(parents=True)
    (asset/'model.sdf').write_text('''<sdf version="1.9"><model name="original">
      <pose>999 0 0 0 0 0</pose><static>true</static><link name="deck">
      <pose>3 0 0 0 0 0</pose><collision name="pile"><pose>2 0 0 0 0 0</pose>
      <geometry><cylinder><radius>.5</radius><length>20</length></cylinder></geometry>
      </collision></link></model></sdf>''')
    body = f'''<model name="array"><pose>100 200 0 0 0 {math.pi/2}</pose><static>true</static>
      <include><uri>model://platform</uri><name>unit</name><pose>10 0 0 0 0 0</pose></include></model>'''
    index = scene(tmp_path, body)
    with pytest.raises(ValueError, match='array::unit::deck::pile'):
        index.check(100., 215., 0., 0., BOAT, margin=0.)
    index.check(100., 210., 0., 0., BOAT, margin=0.)
    index.check(100., 999., 0., 0., BOAT)


def test_box_collision_honors_full_3d_pose_and_vessel_heading(tmp_path):
    index = scene(tmp_path, model('<box><size>20 2 10</size></box>', f'0 0 0 0 0 {math.pi/4}'))
    with pytest.raises(ValueError, match='static scene'):
        index.check(5., 5., math.pi/4, 0., BOAT, margin=0.)
    index.check(5., -5., math.pi/4, 0., BOAT, margin=0.)
    # The vessel's long side, not only its clicked center, intersects the wall.
    long_boat = (np.array([-10., -1., -1.]), np.array([10., 1., 2.]))
    with pytest.raises(ValueError):
        index.check(9., 0., math.pi/2, 0., long_boat, margin=2.)
    index.check(12., 0., 0., 0., BOAT, margin=0.)


def test_batched_mesh_leaves_channels_and_under_bridge_clearance_open(tmp_path):
    mesh = np.concatenate((cube((-15, 0, 0), (4, 8, 20)),
                           cube((15, 0, 0), (4, 8, 20)),
                           cube((0, 0, 10), (34, 8, 2))))
    write_obj(tmp_path/'bridge.obj', mesh)
    index = scene(tmp_path, model('<mesh><uri>bridge.obj</uri></mesh>'))
    index.check(0., 0., 0., 0., BOAT)  # under the deck, between real piers
    index.check(0., 20., 0., 0., BOAT)
    with pytest.raises(ValueError):
        index.check(15., 0., 0., 0., BOAT)
    tall = (np.array([-2., -1., -2.]), np.array([2., 1., 12.]))
    with pytest.raises(ValueError):
        index.check(0., 0., 0., 0., tall)


def test_closed_mesh_rejects_fully_embedded_boat_without_surface_intersection(tmp_path):
    write_obj(tmp_path/'quay.obj', cube((0, 0, 0), (100, 100, 20)))
    index = scene(tmp_path, model('<mesh><uri>quay.obj</uri></mesh>'))
    assert index.obstacles[0].mesh.closed
    with pytest.raises(ValueError):
        index.check(0., 0., 0., 0., BOAT)
    index.check(0., 0., 0., 20., BOAT)
    index.check(0., 0., 0., -20., BOAT)


def test_winding_number_handles_overlapping_closed_submeshes():
    mesh = TriangleMesh(np.concatenate((cube((-.1, 0, 0), (10, 10, 10)),
                                        cube((.1, 0, 0), (10, 10, 10)))))
    assert mesh.closed
    assert mesh.overlaps(np.zeros(3), np.eye(3), np.array([.1, .1, .1]))
    assert not mesh.overlaps(np.array([0, 0, 10]), np.eye(3), np.array([.1, .1, .1]))


def test_closed_solids_touching_on_an_edge_still_reject_embedded_vessels():
    mesh = TriangleMesh(np.concatenate((cube((0, 0, 0), (10, 10, 10)),
                                        cube((10, 10, 0), (10, 10, 10)))))
    assert mesh.closed
    assert mesh.overlaps(np.zeros(3), np.eye(3), np.array([.1, .1, .1]))
    assert not mesh.overlaps(np.array([0, 10, 0]), np.eye(3), np.array([.1, .1, .1]))


def test_collision_surfaces_are_not_filled_by_their_xy_bounding_box(tmp_path):
    write_obj(tmp_path/'triangle.obj', np.array([[[0, 0, 0], [100, 0, 0], [0, 100, 0]]]))
    index = scene(tmp_path, model('<mesh><uri>triangle.obj</uri></mesh>'))
    index.check(80., 80., 0., 0., BOAT)
    with pytest.raises(ValueError):
        index.check(20., 20., 0., 0., BOAT)


def test_water_visuals_and_unanchored_dynamic_models_are_not_static_obstacles(tmp_path):
    body = '''<model name="water"><static>true</static><link name="surface">
      <visual name="water"><geometry><plane><size>10000 10000</size></plane></geometry></visual>
      </link></model>'''+model('<box><size>100 100 100</size></box>', static='false')
    index = scene(tmp_path, body)
    assert not index.obstacles
    index.check(0., 0., 0., 0., BOAT)


def test_numeric_static_flag_is_not_mistaken_for_a_dynamic_model(tmp_path):
    index = scene(tmp_path, model('<box><size>4 4 10</size></box>', static='1'))
    with pytest.raises(ValueError):
        index.check(0., 0., 0., 0., BOAT)


def test_world_anchored_supports_are_checked_even_with_a_dynamic_model_root(tmp_path):
    body = model('<cylinder><radius>5</radius><length>20</length></cylinder>', static='false')
    body = body.replace('</model>', '''<joint name="anchor" type="fixed">
      <parent>world</parent><child>structure</child></joint></model>''')
    with pytest.raises(ValueError):
        scene(tmp_path, body).check(0., 0., 0., 0., BOAT)


def test_plane_contact_and_vessel_geometry_include_link_offsets_and_visuals(tmp_path):
    index = scene(tmp_path, model('<plane><normal>0 0 1</normal><size>100 100</size></plane>'))
    vessel = '''<sdf version="1.9"><model name="boat"><link name="body">
      <pose>10 0 2 0 0 0</pose><collision name="hull"><geometry>
      <box><size>4 2 2</size></box></geometry></collision>
      <visual name="mast"><pose>0 0 4 0 0 0</pose><geometry>
      <box><size>1 1 8</size></box></geometry></visual></link></model></sdf>'''
    low, high = index.vessel_bounds(vessel)
    np.testing.assert_allclose(low, [8, -1, 1])
    np.testing.assert_allclose(high, [12, 1, 10])
    index.check(0., 0., 0., 0., (low, high), margin=0., vertical_margin=0.)
    with pytest.raises(ValueError):
        index.check(0., 0., 0., -2., (low, high), margin=0.)


def test_rectangular_plane_preserves_its_x_and_y_dimensions(tmp_path):
    index = scene(tmp_path, model('<plane><normal>0 0 1</normal><size>100 10</size></plane>'))
    with pytest.raises(ValueError):
        index.check(40., 0., 0., 0., BOAT)
    index.check(0., 40., 0., 0., BOAT)


def test_collada_scene_transforms_units_and_sdf_mesh_scale_are_used(tmp_path):
    (tmp_path/'asset.dae').write_text(dedent('''\
      <COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
      <asset><unit meter=".01"/><up_axis>Z_UP</up_axis></asset>
      <library_geometries><geometry id="g"><mesh>
      <source id="p"><float_array id="pa" count="9">0 0 0 100 0 0 0 100 0</float_array>
      <technique_common><accessor source="#pa" count="3" stride="3"/></technique_common></source>
      <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
      <triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
      </mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="s">
      <node><translate>200 0 0</translate><node><instance_geometry url="#g"/></node></node>
      </visual_scene></library_visual_scenes><scene><instance_visual_scene url="#s"/></scene></COLLADA>'''))
    index = scene(tmp_path, model('<mesh><uri>asset.dae</uri><scale>2 2 2</scale></mesh>'))
    np.testing.assert_allclose(index.obstacles[0].mesh.bounds, [[4, 0, 0], [6, 2, 0]])


@pytest.mark.parametrize('body', [
    '<include><uri>model://missing</uri></include>',
    model('<heightmap><uri>missing.png</uri></heightmap>'),
    model('<box><size>1 1 1</size></box>').replace('<pose>', '<pose relative_to="unknown">'),
    model('<box><size>1 1 1</size></box>').replace('<pose>', '<pose relative_to="__model__">'),
    '<include><uri>model://loop</uri></include>',
])
def test_missing_unsupported_or_cyclic_geometry_fails_closed(tmp_path, body):
    loop = tmp_path/'models/loop'
    loop.mkdir(parents=True)
    (loop/'model.sdf').write_text('''<sdf version="1.9"><model name="loop">
      <include><uri>model://loop</uri></include></model></sdf>''')
    with pytest.raises(ValueError):
        scene(tmp_path, body)


def test_wrong_world_cannot_silently_use_an_unrelated_static_index(tmp_path):
    path = tmp_path/'world.sdf'
    path.write_text('<sdf version="1.9"><world name="not_the_running_world"/></sdf>')
    with pytest.raises(ValueError, match='does not match world'):
        StaticSpawnScene(path, expected_world='ccs_open_water_crop')


@pytest.fixture(scope='module')
def ccs():
    return StaticSpawnScene(PACKAGE/'worlds/ccs_open_water_crop.sdf', resource_paths(PACKAGE),
                            expected_world='ccs_open_water_crop')


@pytest.fixture(scope='module')
def catalog():
    return ShipCatalog(PACKAGE/'description/models/target_fleet/catalog.json')


def test_actual_ccs_pv_pile_is_rejected_without_consulting_any_map(ccs, catalog):
    layout = json.loads((PACKAGE/'worlds/models/ccs_offshore_pv_farm/layout.json').read_text())
    x, y = layout['placements'][147]['center_enu_m']
    bounds = ccs.vessel_bounds(catalog.sdf('vb_rumba', 'diagnostic'))
    with pytest.raises(ValueError, match='CCS Offshore PV Farm'):
        ccs.check(x-18, y-10.5, 0., .2, bounds)
    ccs.check(0., 0., 0., .2, bounds)


def test_actual_pv_passage_and_under_platform_clearance_are_not_blanket_exclusions(ccs, catalog):
    layout = json.loads((PACKAGE/'worlds/models/ccs_offshore_pv_farm/layout.json').read_text())
    x, y = layout['placements'][147]['center_enu_m']
    # A small boat can fit below the upper structure and in a 10 m inter-column lane.
    ccs.check(x, y, 0., .5, BOAT)
    ccs.check(x+35, y, math.pi/2, .5, BOAT)
    tall = ccs.vessel_bounds(catalog.sdf('vb_rumba', 'tall_boat'))
    with pytest.raises(ValueError, match='CCS Offshore PV Farm'):
        ccs.check(x, y, 0., .2, tall)


def test_actual_harbor_pontoons_and_shore_fill_reject_physical_boats(ccs):
    with pytest.raises(ValueError, match='gaogongdao'):
        ccs.check(-198.55, 230.7, 0., .5, BOAT)
    with pytest.raises(ValueError, match='Chart Obstacles|gaogongdao'):
        ccs.check(-145., 245., 0., .5, BOAT)
    ccs.check(-205., 280., 0., .5, BOAT)
