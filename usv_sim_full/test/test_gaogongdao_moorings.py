"""The marina's waterline, complete decorative boats and empty middle berths."""
from collections import Counter
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

shapely = pytest.importorskip('shapely', minversion='2.1')
from shapely.geometry import shape


PACKAGE = Path(__file__).resolve().parents[1]
CHART = PACKAGE/'worlds/models/ccs_chart_obstacles_enc_5km'
SOURCE = PACKAGE/'worlds/models/gaogongdao_harbor/models/gaogongdao_local_harbor_v1'
REPORT = json.loads((CHART/'gaogongdao_contacts.json').read_text())
LAYOUT = REPORT['mooring_layout']


def load(name):
    spec = importlib.util.spec_from_file_location(name, PACKAGE/'tools'/f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


HARBOR = load('prepare_gaogongdao_harbor')
CONNECTED = load('gaogongdao_connected_assets')
CONTACTS = load('gaogongdao_collision_assets')


def triangles(path):
    _, _, faces, vertices = HARBOR.read_obj(path)
    return np.array([vertices[[ref[0]-1 for ref in face]] for face in faces])


def material_triangles(material):
    return triangles(CHART/'meshes'/f'gaogongdao_styled_{material}.obj')


def test_all_twelve_boards_have_a_shared_deck_and_partly_immersed_bases():
    assert LAYOUT['waterline_z_m'] == 0 and LAYOUT['pontoon_deck_z_m'] == .25
    boards = [spec for spec in REPORT['boxes'] if spec['family'].startswith('pontoon')]
    assert len(boards) == 12
    for spec in boards:
        z, height = spec['pose_m_rad'][2], spec['size_m'][2]
        assert z+height/2 == pytest.approx(.25, abs=1e-6)
        assert z-height/2 < 0 < z+height/2
    # Lowering does not change the existing board footprints or middle dimensions.
    original = CONNECTED.load_harbor_triangles(SOURCE/'meshes/harbor_no_bridge.dae')
    original['concrete'], _ = CONNECTED.resize_middle_berths(
        original['concrete'], original['roof'])
    for material in ('roof', 'concrete'):
        before = [original[material][c] for c in CONNECTED._triangle_components(original[material])
                  if original[material][c][:, :, 2].max() < 2]
        after = material_triangles(material)
        after = [after[c] for c in CONNECTED._triangle_components(after)
                 if after[c][:, :, 2].max() < 1]
        assert len(before) == len(after)
        for a, b in zip(before, after):
            np.testing.assert_allclose(a[:, :, :2], b[:, :, :2], atol=1e-6)
    assert REPORT['middle_berth']['measured_widths_m'] == [4.06, 4.06]
    assert REPORT['middle_berth']['measured_depths_m'] == [6., 6., 6.]


def test_four_boats_occupy_separate_end_berths_face_out_and_leave_clear_water():
    assert LAYOUT['boats_by_group'] == {'south': 2, 'middle': 0, 'north': 2}
    assert Counter(boat['group'] for boat in LAYOUT['boats']) == {'south': 2, 'north': 2}
    assert {(boat['group'], boat['bay']) for boat in LAYOUT['boats']} == {
        ('south', 0), ('south', 1), ('north', 0), ('north', 1)}
    boxes = REPORT['boxes']
    boats = [spec for spec in boxes if spec['family'] == 'moored_boat']
    boards = [spec for spec in boxes if spec['family'].startswith('pontoon')]
    board_footprint = shapely.union_all([shape(spec['footprint_local_xy']) for spec in boards])
    mains = sorted([spec for spec in boards if spec['family'] == 'pontoon_main'],
                   key=lambda spec: spec['pose_m_rad'][1])
    for color in ('blue', 'red'):
        components = CONTACTS.components(CHART/'meshes'/f'gaogongdao_styled_{color}.obj',
                                         HARBOR.read_obj)
        assert len(components) == 2
        for points in components:
            center, axis, _, _ = CONNECTED._rect_frame(points)
            boat = min((item for item in LAYOUT['boats'] if item['color'] == color),
                       key=lambda item: np.linalg.norm(center-item['center_local_xy_m']))
            np.testing.assert_allclose(center, boat['center_local_xy_m'], atol=1e-5)
            forward = np.array([math.cos(boat['bow_yaw_rad']), math.sin(boat['bow_yaw_rad'])])
            assert abs(np.dot(axis, forward)) == pytest.approx(1, abs=1e-6)
            u, v = (points[:, :2]-center)@forward, (points[:, :2]-center)@[-forward[1], forward[0]]
            # Bow vertices converge to one point; stern vertices remain wide.
            assert np.ptp(v[np.isclose(u, u.max(), atol=1e-3)]) < .001
            assert np.ptp(v[np.isclose(u, u.min(), atol=1e-3)]) > 2
            main = mains[0 if boat['group'] == 'south' else 2]
            assert np.dot(center-main['pose_m_rad'][:2], forward) > 0
            fingers = [spec for spec in boards if spec['family'] == 'pontoon_finger'
                       and np.linalg.norm(np.array(spec['pose_m_rad'][:2])-main['pose_m_rad'][:2]) < 30]
            assert len(fingers) == 3
            assert all(abs(np.dot(forward, [math.cos(f['pose_m_rad'][5]),
                                           math.sin(f['pose_m_rad'][5])])) > .99999
                       for f in fingers)
            footprint = CONTACTS.footprint(points)
            assert footprint.distance(board_footprint) >= .599
            assert footprint.distance(shape(mains[1]['footprint_local_xy'])) > 40
    for i, spec in enumerate(boats):
        footprint = shape(spec['footprint_local_xy'])
        assert all(footprint.distance(shape(other['footprint_local_xy'])) > .5
                   for other in boats[i+1:])


def test_complete_boats_keep_original_shape_cabins_windows_and_waterline():
    original = CONNECTED.load_harbor_triangles(SOURCE/'meshes/harbor_no_bridge.dae')
    generated = {name: material_triangles(name) for name in ('blue', 'red', 'concrete', 'dark')}
    for material in ('concrete', 'dark'):
        low = [c for c in CONNECTED._triangle_components(generated[material])
               if generated[material][c][:, :, 2].min() >= .9
               and generated[material][c][:, :, 2].max() < 2.5]
        assert len(low) == 4  # no orphaned cabins/windows from the removed ten boats
    for boat in LAYOUT['boats']:
        color = boat['color']
        source_center = np.array(boat['source_center_local_xy_m'])
        source_hulls = [original[color][c] for c in CONNECTED._triangle_components(original[color])]
        source_hull = min(source_hulls, key=lambda t: np.linalg.norm(
            CONNECTED._rect_frame(t.reshape(-1, 3))[0]-source_center))
        hull_points = source_hull.reshape(-1, 3)
        _, axis, _, _ = CONNECTED._rect_frame(hull_points)
        normal = np.array([-axis[1], axis[0]])
        u, v = (hull_points[:, :2]-source_center)@axis, (hull_points[:, :2]-source_center)@normal
        if np.ptp(v[np.isclose(u, u.max(), atol=1e-3)]) > 1:
            axis = -axis
        angle = boat['bow_yaw_rad']-math.atan2(axis[1], axis[0])
        rotation = np.array([[math.cos(angle), -math.sin(angle)],
                             [math.sin(angle), math.cos(angle)]])
        source_footprint = CONTACTS.footprint(hull_points).buffer(.001)
        for material in (color, 'concrete', 'dark'):
            pieces = [original[material][c] for c in CONNECTED._triangle_components(original[material])
                      if original[material][c][:, :, 2].max() < 2.5
                      and source_footprint.covers(CONTACTS.footprint(
                          original[material][c].reshape(-1, 3)))]
            assert len(pieces) == 1
            expected = pieces[0].copy()
            expected[:, :, :2] = (expected[:, :, :2]-source_center)@rotation.T+boat['center_local_xy_m']
            candidates = [generated[material][c] for c in CONNECTED._triangle_components(generated[material])]
            actual = min(candidates, key=lambda t: np.linalg.norm(
                t.mean(axis=(0, 1))-expected.mean(axis=(0, 1))))
            assert actual.shape == expected.shape
            # Compare original rigidly transformed vertices, independently of OBJ indexing.
            distances = np.linalg.norm(actual.reshape(-1, 3)[:, None]-expected.reshape(-1, 3), axis=2)
            assert distances.min(axis=1).max() < 2e-6
            assert distances.min(axis=0).max() < 2e-6
        assert hull_points[:, 2].min() == -.55 and hull_points[:, 2].max() == .95


def test_three_graded_gangways_share_exact_closed_visual_and_contact_geometry():
    mesh = CHART/LAYOUT['gangway_contact_mesh']
    contact = triangles(mesh)
    visual = material_triangles('concrete')
    visual_ramps = [visual[c] for c in CONNECTED._triangle_components(visual)
                    if visual[c][:, :, 2].max() > 3.1 and visual[c][:, :, 2].min() < .01]
    assert len(visual_ramps) == len(LAYOUT['gangways']) == 3
    np.testing.assert_allclose(contact, np.concatenate(visual_ramps), atol=1e-6)
    attrs, _, faces, _ = HARBOR.read_obj(mesh)
    edges = Counter(tuple(sorted((a[0], b[0]))) for f in faces for a, b in zip(f, f[1:]+f[:1]))
    assert set(edges.values()) == {2}
    assert attrs['vn'] and all(ref[2] > 0 for f in faces for ref in f)
    for spec, ramp in zip(LAYOUT['gangways'], visual_ramps):
        points = ramp.reshape(-1, 3)
        low, high = np.array(spec['low_end_local_xy_m']), np.array(spec['high_end_local_xy_m'])
        direction = (high-low)/np.linalg.norm(high-low)
        along = (points[:, :2]-low)@direction
        expected_top = .25+2.95*along/np.linalg.norm(high-low)
        assert np.all(np.isclose(points[:, 2], expected_top, atol=2e-5)
                      | np.isclose(points[:, 2], expected_top-.25, atol=2e-5))
        # The supplied slab corners are rounded to 0.1 mm in XY.
        assert points[np.isclose(along, along.min(), atol=1e-3), 2].max() == pytest.approx(.25, abs=3e-5)
        assert points[np.isclose(along, along.max(), atol=1e-3), 2].max() == pytest.approx(3.2, abs=3e-5)


def test_other_harbor_buildings_walls_and_quayside_details_are_unchanged():
    original = CONNECTED.load_harbor_triangles(SOURCE/'meshes/harbor_no_bridge.dae')
    for material in ('green', 'sand', 'roof', 'dark', 'concrete'):
        before, after = original[material], material_triangles(material)
        if material in ('roof', 'dark', 'concrete'):
            before = before[before[:, :, 2].max(axis=1) > 3.21]
            after = after[after[:, :, 2].max(axis=1) > 3.21]
        np.testing.assert_allclose(before, after, atol=1e-6)
