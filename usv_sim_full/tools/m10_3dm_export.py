#!/usr/bin/env python3
"""从 Rhino 3DM 展示模型导出 M10 Gazebo 外观网格。

源文件是展示用小比例模型，不是实船尺寸。脚本按给定总长等比放大，剔除加工线、
内饰、展示支架和微小高面数零件，修补船体并写成 COLLADA DAE。

依赖（不随 ROS 工作空间安装）：

    pip install rhino3dm fast_simplification pymeshfix numpy

用法：

    python3 tools/m10_3dm_export.py \\
        --source "/home/cc-liu/model/M10总体加工文件（含内饰）.3dm" \\
        --length 10.0 --draft 0.65

默认输出 description/models/M10-Base/mesh/M10_body.dae，并在同目录写
M10_export_info.json。脚本只生成外观，不生成碰撞、质量或浮力参数；这些在
description/urdf/m10_no_battery.urdf.xacro 和 CCS 配置中定义。
"""

from __future__ import annotations

import argparse
import json
import time
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import numpy as np

try:
    import rhino3dm
    import fast_simplification
    import pymeshfix
except ImportError as exc:  # pragma: no cover - 依赖缺失时给出可操作提示
    raise SystemExit(
        '缺少导出依赖，请先运行: pip install rhino3dm fast_simplification pymeshfix numpy'
    ) from exc

# 源模型中船体外壳的对象索引；这是当前 M10 加工文件的稳定标识。
HULL_OBJECT_INDEX = 1913
# CAD 中左右舷外机的机罩、下部壳体与螺旋桨，保持原船体坐标。
M10_PROPULSION_IDS = {
    'ad3fb901-8b0f-4270-90d8-a412f214ae26',
    '49fa10fe-8ba8-4a70-b520-de5dd9c5ee93',
    '4e6f9f05-9fa4-4652-b087-abb90745f193',
    '3a89ff21-f5cf-486e-9ad9-4c2698f91ee9',
    '12795611-4260-44f4-8180-5794d3b692a0',
    '496d69c4-dfd5-406a-85e8-0f6cef7f39ff',
}
DECK_Z = 4712.5
# 小于该尺寸（放大后、米）且面数较高的零件视为螺栓/装饰件，不进入外观网格。
MIN_DETAIL_M = 0.04
MIN_ANY_M = 0.015
# 只简化经修复的船壳，其余零件保留原始面以避免破面。
HULL_TARGET_FACES = 60000

DRONE_LAYERS = {
    '机体', '摄像头', '四条腿', '灯光', '机翼', '机翼1', '机翼2', '机翼3', '机翼4',
    '机翼前', '前玻璃', '玻璃', '镜头', '装饰顶园', '装饰跑道园',
}
HARDWARE_LAYERS = {'船体-ok', '0', '图层 03', '图层 04', '图层 05', '图层 06', '20', '1'}
MAST_LAYERS = {'舾装机构-ok'}
ELECTRONICS_LAYERS = {'电气电控-ok'}
LIGHT_LEAVES = {'发光橙', '发光绿'}

MATERIALS = {
    'hull': ((0.90, 0.91, 0.92), (0.12, 0.13, 0.14), None),
    'superstructure': ((0.95, 0.95, 0.93), (0.15, 0.15, 0.14), None),
    'glass': ((0.05, 0.09, 0.14), (0.35, 0.40, 0.45), None),
    'deck': ((0.58, 0.61, 0.64), (0.10, 0.10, 0.11), None),
    'hardware': ((0.22, 0.24, 0.27), (0.10, 0.10, 0.11), None),
    'mast': ((0.13, 0.13, 0.14), (0.04, 0.04, 0.04), None),
    'electronics': ((0.72, 0.74, 0.76), (0.10, 0.10, 0.11), None),
    'light': ((1.0, 0.55, 0.05), (0.05, 0.02, 0.0), (1.0, 0.35, 0.0)),
    'propulsion': ((0.22, 0.24, 0.27), (0.10, 0.10, 0.11), None),
}
NS = 'http://www.collada.org/2005/11/COLLADASchema'


def _triangulate_faces(faces, reversed_face=False):
    """Rhino triangles repeat their third index; quads need two triangles."""
    triangles = []
    for a, b, c, d in faces:
        triangles.append((a, b, c))
        if c != d:
            triangles.append((a, c, d))
    f = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    return f[:, [0, 2, 1]] if reversed_face else f


def _mesh_chunks(obj) -> list[tuple[np.ndarray, np.ndarray]]:
    """把一个 Rhino 对象转成三角网格块；Brep 逐面取 Render 网格。"""
    chunks = []
    name = type(obj.Geometry).__name__
    if name == 'Mesh':
        meshes = [(obj.Geometry, False)]
    elif name == 'Brep':
        meshes = [(face.GetMesh(rhino3dm.MeshType.Render), face.OrientationIsReversed)
                  for face in obj.Geometry.Faces]
    elif name == 'Extrusion':
        meshes = [(obj.Geometry.GetMesh(rhino3dm.MeshType.Render), False)]
    else:
        return chunks
    for mesh, reversed_face in meshes:
        if mesh is None or len(mesh.Vertices) == 0 or len(mesh.Faces) == 0:
            continue
        v = np.array([[mesh.Vertices[i].X, mesh.Vertices[i].Y, mesh.Vertices[i].Z]
                      for i in range(len(mesh.Vertices))], dtype=np.float64)
        f = _triangulate_faces((mesh.Faces[i] for i in range(len(mesh.Faces))),
                               reversed_face)
        chunks.append((v, f))
    return chunks


def _join(chunks):
    verts, faces, base = [], [], 0
    for v, f in chunks:
        verts.append(v)
        faces.append(f + base)
        base += len(v)
    return np.vstack(verts), np.vstack(faces)


def _weld(v, f, step=0.01):
    """合并 Rhino 常见的坐标重复顶点，避免简化时沿接缝开口。"""
    key = np.round(v / step).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    f2 = inv[f]
    good = (f2[:, 0] != f2[:, 1]) & (f2[:, 1] != f2[:, 2]) & (f2[:, 2] != f2[:, 0])
    return uniq.astype(np.float64) * step, f2[good]


def _classify(index, layer_path, v):
    top = layer_path.split('::')[0]
    leaf = layer_path.split('::')[-1]
    bmin, bmax = v.min(0), v.max(0)
    if index == HULL_OBJECT_INDEX:
        return 'hull', bmin, bmax
    if top in DRONE_LAYERS:
        # 展示无人机/负载是独立摆放件，没有安装支架；放进仿真会悬空，直接剔除。
        return None, bmin, bmax
    if top in MAST_LAYERS:
        return ('light' if leaf in LIGHT_LEAVES else 'mast'), bmin, bmax
    if top in ELECTRONICS_LAYERS:
        return 'electronics', bmin, bmax
    if top in HARDWARE_LAYERS:
        return 'hardware', bmin, bmax
    if bmin[2] > 4800:
        return 'superstructure', bmin, bmax
    if top == '图层 02':
        return 'glass', bmin, bmax
    if top == '图层 01':
        return 'deck', bmin, bmax
    return 'superstructure', bmin, bmax


def _keep(index, v, bmin, bmax):
    if index == HULL_OBJECT_INDEX:
        return True
    if bmax[0] < -21960 or bmin[0] > -18340:
        return False
    if bmax[1] < -600 or bmin[1] > 600:
        return False
    if bmax[2] < 4190 or bmin[2] > 5920:
        return False
    cx, cy = (bmin[0] + bmax[0]) / 2, (bmin[1] + bmax[1]) / 2
    if abs(cy) > 600 or not (-21950 < cx < -18350):
        return False
    if bmax[2] < DECK_Z:
        return False
    dims = bmax - bmin
    if dims.min() < 12 and bmax[2] < 4780 and bmin[2] < 4650:
        return False
    return True


def _sub(parent, tag, attrib=None, text=None):
    el = ET.SubElement(parent, '{%s}%s' % (NS, tag), attrib or {})
    if text is not None:
        el.text = text
    return el


def _write_dae(path: Path, parts, materials):
    root = ET.Element('{%s}COLLADA' % NS, {'version': '1.4.1'})
    asset = _sub(root, 'asset')
    _sub(_sub(asset, 'contributor'), 'authoring_tool',
         text='usv_sim_full M10 3DM export')
    _sub(asset, 'unit', {'name': 'meter', 'meter': '1'})
    _sub(asset, 'up_axis', text='Z_UP')

    effects = _sub(root, 'library_effects')
    mat_lib = _sub(root, 'library_materials')
    for name, (diffuse, specular, emission) in materials.items():
        effect = _sub(effects, 'effect', {'id': f'{name}-effect'})
        phong = _sub(_sub(_sub(effect, 'profile_COMMON'), 'technique', {'sid': 'common'}), 'phong')
        _sub(_sub(phong, 'ambient'), 'color', {'sid': 'ambient'}, '0.05 0.05 0.05 1')
        _sub(_sub(phong, 'diffuse'), 'color', {'sid': 'diffuse'},
             ' '.join(f'{c:.4f}' for c in diffuse) + ' 1')
        _sub(_sub(phong, 'specular'), 'color', {'sid': 'specular'},
             ' '.join(f'{c:.4f}' for c in specular) + ' 1')
        _sub(_sub(phong, 'shininess'), 'float', {'sid': 'shininess'}, '12')
        if emission is not None:
            _sub(_sub(phong, 'emission'), 'color', {'sid': 'emission'},
                 ' '.join(f'{c:.4f}' for c in emission) + ' 1')
        material = _sub(mat_lib, 'material', {'id': f'{name}-material', 'name': name})
        _sub(material, 'instance_effect', {'url': f'#{name}-effect'})

    geometries = _sub(root, 'library_geometries')
    for name, (v, f) in parts.items():
        if len(f) == 0:
            continue
        normals = np.zeros_like(v)
        tri = v[f]
        face_normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        for k in range(3):
            np.add.at(normals, f[:, k], face_normals)
        lengths = np.linalg.norm(normals, axis=1)
        lengths[lengths == 0] = 1
        normals /= lengths[:, None]

        geo = _sub(geometries, 'geometry', {'id': f'{name}-mesh', 'name': name})
        mesh = _sub(geo, 'mesh')
        positions = _sub(mesh, 'source', {'id': f'{name}-positions'})
        arr = _sub(positions, 'float_array',
                   {'id': f'{name}-positions-array', 'count': str(v.size)})
        arr.text = ' '.join(f'{x:.6f}' for x in v.ravel())
        acc = _sub(_sub(positions, 'technique_common'), 'accessor',
                   {'source': f'#{name}-positions-array', 'count': str(len(v)), 'stride': '3'})
        for axis in 'XYZ':
            _sub(acc, 'param', {'name': axis, 'type': 'float'})

        normal_src = _sub(mesh, 'source', {'id': f'{name}-normals'})
        narr = _sub(normal_src, 'float_array',
                    {'id': f'{name}-normals-array', 'count': str(normals.size)})
        narr.text = ' '.join(f'{x:.5f}' for x in normals.ravel())
        nacc = _sub(_sub(normal_src, 'technique_common'), 'accessor',
                    {'source': f'#{name}-normals-array', 'count': str(len(normals)), 'stride': '3'})
        for axis in 'XYZ':
            _sub(nacc, 'param', {'name': axis, 'type': 'float'})

        vertices = _sub(mesh, 'vertices', {'id': f'{name}-vertices'})
        _sub(vertices, 'input', {'semantic': 'POSITION', 'source': f'#{name}-positions'})
        triangles = _sub(mesh, 'triangles',
                         {'material': f'{name}-material', 'count': str(len(f))})
        _sub(triangles, 'input',
             {'semantic': 'VERTEX', 'source': f'#{name}-vertices', 'offset': '0'})
        _sub(triangles, 'input',
             {'semantic': 'NORMAL', 'source': f'#{name}-normals', 'offset': '1'})
        _sub(triangles, 'p', text=' '.join(f'{a} {a}' for a in f.ravel()))
        # Rhino 的薄板和部分 Brep 面在 Gazebo 中可能被背面剔除。双向输出
        # 这些非船壳部件，避免从另一侧看见破洞；船壳及推进器保留单面。
        if name not in ('hull', 'propulsion'):
            back = _sub(mesh, 'triangles',
                        {'material': f'{name}-material', 'count': str(len(f))})
            _sub(back, 'input',
                 {'semantic': 'VERTEX', 'source': f'#{name}-vertices', 'offset': '0'})
            _sub(back, 'input',
                 {'semantic': 'NORMAL', 'source': f'#{name}-normals', 'offset': '1'})
            _sub(back, 'p', text=' '.join(
                f'{a} {a}' for a in f[:, [0, 2, 1]].ravel()))

    scene = _sub(_sub(root, 'library_visual_scenes'),
                 'visual_scene', {'id': 'Scene', 'name': 'Scene'})
    for name, (_, f) in parts.items():
        if len(f) == 0:
            continue
        node = _sub(scene, 'node', {'id': f'{name}-node', 'name': name, 'type': 'NODE'})
        _sub(node, 'matrix', {'sid': 'transform'}, '1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1')
        inst = _sub(node, 'instance_geometry', {'url': f'#{name}-mesh'})
        common = _sub(_sub(inst, 'bind_material'), 'technique_common')
        _sub(common, 'instance_material',
             {'symbol': f'{name}-material', 'target': f'#{name}-material'})
    _sub(_sub(root, 'scene'), 'instance_visual_scene', {'url': '#Scene'})

    ET.register_namespace('', NS)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def export(source: str, output: Path, target_length: float, draft: float):
    t_start = time.time()
    doc = rhino3dm.File3dm.Read(source)
    if doc is None:
        raise SystemExit(f'无法读取 3DM: {source}')
    layers = {layer.Index: layer for layer in doc.Layers}
    if doc.Settings.ModelUnitSystem != rhino3dm.UnitSystem.Millimeters:
        raise SystemExit('当前导出器按毫米源文件编写，模型单位不是毫米')
    if len(doc.Objects) <= HULL_OBJECT_INDEX:
        raise SystemExit('源文件对象数量不足，无法定位船体外壳')

    # 用船体外壳本身的长度估算比例，仅用于按尺寸剔除微小零件。
    # 不能用全部对象：加工二维线和展示支架会把包络拉长，导致剔除阈值失真。
    hull_chunks = _mesh_chunks(doc.Objects[HULL_OBJECT_INDEX])
    if not hull_chunks:
        raise SystemExit('船体外壳对象没有可用网格')
    hull_v, _ = _join(hull_chunks)
    hull_length_mm = float(hull_v[:, 0].max() - hull_v[:, 0].min())
    scale_guess = target_length / hull_length_mm

    raw = defaultdict(list)
    for index, obj in enumerate(doc.Objects):
        chunks = _mesh_chunks(obj)
        if not chunks:
            continue
        v, f = _join(chunks)
        layer_path = layers[obj.Attributes.LayerIndex].FullPath
        key, bmin, bmax = _classify(index, layer_path, v)
        is_propulsion = str(obj.Attributes.Id) in M10_PROPULSION_IDS
        if is_propulsion:
            key = 'propulsion'
        if key is None or (not is_propulsion and not _keep(index, v, bmin, bmax)):
            continue
        max_dim = float(((bmax - bmin) * scale_guess).max())
        if (max_dim < MIN_DETAIL_M and len(f) >= 300) or max_dim < MIN_ANY_M:
            continue
        raw[key].append((index, v, f))

    found_propulsion = {str(obj.Attributes.Id) for obj in doc.Objects
                        if str(obj.Attributes.Id) in M10_PROPULSION_IDS}
    if found_propulsion != M10_PROPULSION_IDS or len(raw['propulsion']) != 6:
        raise SystemExit('无法完整找到 3DM 中的六个左右推进器网格')
    # 推进器伸出艉板之外，不能把它算进用于标定 10 米船壳的包络。
    all_verts = np.vstack([v for key, items in raw.items() if key != 'propulsion'
                           for _, v, _ in items])
    bmin, bmax = all_verts.min(0), all_verts.max(0)
    scale = target_length / (bmax[0] - bmin[0])
    x_center = (bmin[0] + bmax[0]) / 2
    z_water = bmin[2] + draft / scale

    parts = {}
    report = []
    for key, items in raw.items():
        verts, faces, base = [], [], 0
        src_tris = out_tris = 0
        for index, v, f in items:
            src_tris += len(f)
            v, f = _weld(v, f)
            if key == 'hull':
                fixer = pymeshfix.MeshFix(v, f)
                fixer.repair()
                v = np.asarray(fixer.points, dtype=np.float64)
                f = np.asarray(fixer.faces, dtype=np.int64)
                if len(f) > HULL_TARGET_FACES:
                    v, f = fast_simplification.simplify(
                        v, f, target_reduction=1.0 - HULL_TARGET_FACES / len(f))
            # 保留其余零件原始面；激进简化会破坏薄板和开口零件。
            v = np.column_stack(((v[:, 0] - x_center) * scale,
                                 v[:, 1] * scale,
                                 (v[:, 2] - z_water) * scale))
            verts.append(v)
            faces.append(f + base)
            base += len(v)
            out_tris += len(f)
        parts[key] = (np.vstack(verts), np.vstack(faces))
        report.append({'group': key, 'objects': len(items),
                       'source_triangles': src_tris, 'triangles': out_tris})

    output.parent.mkdir(parents=True, exist_ok=True)
    _write_dae(output, parts, MATERIALS)
    info = {
        'source_file': str(Path(source).resolve()),
        'source_units': 'mm',
        'source_note': 'small-scale display model scaled to the requested overall hull length',
        'model_bbox_mm': {'min': bmin.tolist(), 'max': bmax.tolist()},
        'model_length_mm': float(bmax[0] - bmin[0]),
        'target_length_m': float(target_length),
        'scale_factor': float(scale * 1000.0),
        'output_beam_m': float((bmax[1] - bmin[1]) * scale),
        'output_height_m': float((bmax[2] - bmin[2]) * scale),
        'design_draft_m': float(draft),
        'waterline_model_z_mm': float(z_water),
        'groups': report,
        'triangle_count': int(sum(len(f) * (1 if key in ('hull', 'propulsion') else 2)
                                  for key, (_, f) in parts.items())),
        'dae_bytes': output.stat().st_size,
        'export_seconds': round(time.time() - t_start, 1),
    }
    (output.parent.parent / 'M10_export_info.json').write_text(
        json.dumps(info, indent=2), encoding='utf-8')
    print(json.dumps(info, indent=2))


def main():
    package_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='M10 3DM 展示模型导出 Gazebo DAE')
    parser.add_argument('--source', required=True, help='Rhino .3dm 文件路径')
    parser.add_argument('--output', type=Path,
                        default=package_root / 'description/models/M10-Base/mesh/M10_body.dae',
                        help='输出 DAE 路径')
    parser.add_argument('--length', type=float, default=10.0, help='目标船体总长，米')
    parser.add_argument('--draft', type=float, default=0.65, help='估算静水吃水，米')
    args = parser.parse_args()
    export(args.source, args.output, args.length, args.draft)


if __name__ == '__main__':
    main()
