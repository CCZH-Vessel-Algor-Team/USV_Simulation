"""Read-only SDF collision index for physical target placement, independent of /map.

Meshes stay as triangle surfaces, not one enclosing box around an island, bridge
or batched PV array. Watertight meshes also reject fully embedded vessels.
Primitive round shapes use conservative oriented boxes. No Gazebo/ROS calls or
resource downloads are made here.
"""
from dataclasses import dataclass
import math
import os
from pathlib import Path
import struct
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

import numpy as np


def _numbers(text, count):
    result = np.fromstring(text or '', sep=' ')
    if len(result) != count or not np.isfinite(result).all():
        raise ValueError(f'Expected {count} finite geometry/pose values: {text!r}')
    return result


def _boolean(text):
    value = str(text).strip().lower()
    if value not in ('true', 'false', '1', '0'):
        raise ValueError(f'Invalid SDF boolean: {text!r}')
    return value in ('true', '1')


def pose_matrix(element):
    result = np.eye(4)
    if element is None:
        return result
    if element.get('relative_to', ''):
        raise ValueError('Spawn scene requires resolved SDF poses; relative_to is unsupported')
    if element.get('rotation_format', 'euler_rpy') != 'euler_rpy':
        raise ValueError('Spawn scene requires Euler SDF poses')
    xyzrpy = _numbers(element.text, 6)
    roll, pitch, yaw = xyzrpy[3:]
    if _boolean(element.get('degrees', 'false')):
        roll, pitch, yaw = np.radians((roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]]
    result[:3, 3] = xyzrpy[:3]
    return result


def _corners(low, high):
    return np.array([[x, y, z] for x in (low[0], high[0])
                     for y in (low[1], high[1]) for z in (low[2], high[2])])


def _transform(points, matrix):
    return points@matrix[:3, :3].T+matrix[:3, 3]


def _triangles_hit_box(triangles, half):
    """13-axis triangle/axis-aligned-box SAT; input is in the box frame."""
    if not len(triangles):
        return False
    active = np.ones(len(triangles), dtype=bool)
    edges = np.roll(triangles, -1, axis=1)-triangles
    axes = [np.broadcast_to(axis, (len(triangles), 3)) for axis in np.eye(3)]
    axes.append(np.cross(edges[:, 0], edges[:, 1]))
    for edge in edges.transpose(1, 0, 2):
        axes.extend(np.cross(edge, axis) for axis in np.eye(3))
    for axis in axes:
        projection = np.einsum('nvi,ni->nv', triangles, axis)
        radius = np.abs(axis)@half
        active &= (projection.min(axis=1) <= radius+1e-8) & (projection.max(axis=1) >= -radius-1e-8)
        if not active.any():
            return False
    return True


def _boxes_overlap(center, rotation, half, other_center, other_rotation, other_half):
    delta = other_center-center
    axes = [*rotation.T, *other_rotation.T]
    axes.extend(np.cross(a, b) for a in rotation.T for b in other_rotation.T)
    for axis in axes:
        radius = np.abs(axis@rotation)@half+np.abs(axis@other_rotation)@other_half
        if abs(delta@axis) > radius+1e-8:
            return False
    return True


class TriangleMesh:
    def __init__(self, triangles):
        self.triangles = np.asarray(triangles, dtype=float)
        if self.triangles.ndim != 3 or self.triangles.shape[1:] != (3, 3) or not np.isfinite(self.triangles).all():
            raise ValueError('Invalid collision mesh triangles')
        areas = np.linalg.norm(np.cross(self.triangles[:, 1]-self.triangles[:, 0],
                                       self.triangles[:, 2]-self.triangles[:, 0]), axis=1)
        self.triangles = self.triangles[areas > 1e-12]
        if not len(self.triangles):
            raise ValueError('Empty collision mesh')
        self.low = self.triangles.min(axis=1)
        self.high = self.triangles.max(axis=1)
        self.bounds = self.low.min(axis=0), self.high.max(axis=0)
        # Position seams in OBJ/DAE must not turn a closed solid into an open surface.
        _, indices = np.unique(np.round(self.triangles.reshape(-1, 3), 6), axis=0, return_inverse=True)
        indices = indices.reshape(-1, 3)
        edges = np.concatenate((indices[:, [0, 1]], indices[:, [1, 2]], indices[:, [2, 0]]))
        _, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0,
                                       return_inverse=True, return_counts=True)
        balance = np.bincount(inverse, weights=np.where(edges[:, 0] < edges[:, 1], 1, -1))
        # Separate closed solids can touch at one shared edge (four uses after
        # welding). They still enclose volume when every directed edge balances.
        self.closed = bool(np.all(counts >= 2) and np.all(balance == 0))

    def overlaps(self, center, rotation, half):
        extent = np.abs(rotation)@half
        selected = np.all(self.low <= center+extent, axis=1) & np.all(self.high >= center-extent, axis=1)
        if _triangles_hit_box((self.triangles[selected]-center)@rotation, half):
            return True
        if not self.closed or np.any(center < self.bounds[0]) or np.any(center > self.bounds[1]):
            return False
        # Generalized winding number, including disjoint/overlapping closed solids.
        # A triangle-surface test alone misses a small vessel wholly inside a quay.
        a, b, c = (self.triangles-center).transpose(1, 0, 2)
        la, lb, lc = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1), np.linalg.norm(c, axis=1)
        numerator = np.einsum('ij,ij->i', a, np.cross(b, c))
        denominator = la*lb*lc+np.einsum('ij,ij->i', a, b)*lc+np.einsum('ij,ij->i', b, c)*la+np.einsum('ij,ij->i', c, a)*lb
        return abs(np.arctan2(numerator, denominator).sum()*2) > 2*math.pi


def _obj_triangles(path):
    vertices, faces = [], []
    with path.open() as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == 'v':
                vertices.append([float(v) for v in fields[1:4]])
            elif fields[0] == 'f':
                refs = [int(value.split('/')[0]) for value in fields[1:]]
                refs = [value-1 if value > 0 else len(vertices)+value for value in refs]
                if len(refs) < 3 or any(value < 0 or value >= len(vertices) for value in refs):
                    raise ValueError(f'Invalid OBJ face: {path}')
                faces.extend((refs[0], refs[i], refs[i+1]) for i in range(1, len(refs)-1))
    if not vertices or not faces:
        raise ValueError(f'Empty OBJ collision mesh: {path}')
    return np.asarray(vertices)[np.asarray(faces, dtype=int)]


def _dae_triangles(path):
    root = ET.parse(path).getroot()
    ns = {'d': 'http://www.collada.org/2005/11/COLLADASchema'}
    geometries = {}
    for geometry in root.findall('d:library_geometries/d:geometry', ns):
        mesh = geometry.find('d:mesh', ns)
        if mesh is None:
            continue
        sources = {}
        for source in mesh.findall('d:source', ns):
            accessor = source.find('d:technique_common/d:accessor', ns)
            array = source.find('d:float_array', ns)
            if accessor is not None and array is not None:
                stride = int(accessor.get('stride', '1'))
                values = np.fromstring(array.text or '', sep=' ')
                offset, count = int(accessor.get('offset', '0')), int(accessor.get('count'))
                sources[source.get('id')] = values[offset:offset+count*stride].reshape(-1, stride)
        vertices = {v.get('id'): v.find("d:input[@semantic='POSITION']", ns).get('source').lstrip('#')
                    for v in mesh.findall('d:vertices', ns)}
        result = []
        for primitive in mesh:
            kind = primitive.tag.rsplit('}', 1)[-1]
            if kind not in ('triangles', 'polylist', 'polygons'):
                if kind in ('trifans', 'tristrips', 'lines', 'linestrips'):
                    raise ValueError(f'Unsupported COLLADA primitive {kind}: {path}')
                continue
            inputs = primitive.findall('d:input', ns)
            position = next((i for i in inputs if i.get('semantic') in ('VERTEX', 'POSITION')), None)
            if position is None:
                raise ValueError(f'Missing COLLADA positions: {path}')
            source = position.get('source').lstrip('#')
            points = sources[vertices.get(source, source)][:, :3]
            stride = max(int(i.get('offset', '0')) for i in inputs)+1
            offset = int(position.get('offset', '0'))
            polygons = []
            for p in primitive.findall('d:p', ns):
                indices = np.fromstring(p.text or '', sep=' ', dtype=int).reshape(-1, stride)[:, offset]
                counts = ([3]*(len(indices)//3) if kind == 'triangles' else
                          list(map(int, primitive.findtext('d:vcount', namespaces=ns).split()))
                          if kind == 'polylist' else [len(indices)])
                start = 0
                for count in counts:
                    polygons.append(indices[start:start+count])
                    start += count
                if start != len(indices):
                    raise ValueError(f'Invalid COLLADA indices: {path}')
            for polygon in polygons:
                result.extend(points[[polygon[0], polygon[i], polygon[i+1]]]
                              for i in range(1, len(polygon)-1))
        if result:
            geometries[geometry.get('id')] = np.asarray(result)
    result = []
    nodes = {node.get('id'): node for node in root.findall('.//d:node', ns) if node.get('id')}

    def visit(node, parent, stack=()):
        if id(node) in stack:
            raise ValueError(f'Cyclic COLLADA nodes: {path}')
        transform = parent.copy()
        for item in node:
            kind = item.tag.rsplit('}', 1)[-1]
            local = np.eye(4)
            if kind == 'matrix':
                local = _numbers(item.text, 16).reshape(4, 4).T
            elif kind == 'translate':
                local[:3, 3] = _numbers(item.text, 3)
            elif kind == 'scale':
                local[np.arange(3), np.arange(3)] = _numbers(item.text, 3)
            elif kind == 'rotate':
                x, y, z, degrees = _numbers(item.text, 4)
                axis = np.array([x, y, z])
                if np.linalg.norm(axis) < 1e-12:
                    raise ValueError(f'Invalid COLLADA rotation: {path}')
                axis /= np.linalg.norm(axis)
                x, y, z = axis
                cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                angle = math.radians(degrees)
                local[:3, :3] = np.eye(3)*math.cos(angle)+(1-math.cos(angle))*np.outer(axis, axis)+math.sin(angle)*cross
            else:
                continue
            transform = transform@local
        for instance in node.findall('d:instance_geometry', ns):
            triangles = geometries[instance.get('url').lstrip('#')]
            result.append(_transform(triangles, transform))
        for child in node.findall('d:node', ns):
            visit(child, transform, (*stack, id(node)))
        for child in node.findall('d:instance_node', ns):
            visit(nodes[child.get('url').lstrip('#')], transform, (*stack, id(node)))

    scene_id = root.find('d:scene/d:instance_visual_scene', ns)
    if scene_id is None:
        raise ValueError(f'Missing COLLADA scene: {path}')
    scene = root.find(f"d:library_visual_scenes/d:visual_scene[@id='{scene_id.get('url').lstrip('#')}']", ns)
    for node in scene.findall('d:node', ns):
        visit(node, np.eye(4))
    if not result:
        raise ValueError(f'Empty COLLADA scene: {path}')
    triangles = np.concatenate(result)
    unit = root.find('d:asset/d:unit', ns)
    triangles *= float(unit.get('meter', '1')) if unit is not None else 1.
    up = root.findtext('d:asset/d:up_axis', default='Y_UP', namespaces=ns)
    if up == 'Y_UP':
        triangles = triangles[:, :, [0, 2, 1]]*np.array([1, -1, 1])
    elif up == 'X_UP':
        triangles = triangles[:, :, [2, 1, 0]]*np.array([-1, 1, 1])
    elif up != 'Z_UP':
        raise ValueError(f'Unsupported COLLADA up axis: {up}')
    return triangles


def _mesh_triangles(path):
    if path.suffix.lower() == '.obj':
        return _obj_triangles(path)
    if path.suffix.lower() == '.dae':
        return _dae_triangles(path)
    if path.suffix.lower() == '.stl':
        data = path.read_bytes()
        if len(data) >= 84 and len(data) == 84+50*struct.unpack_from('<I', data, 80)[0]:
            dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
            return np.frombuffer(data, dtype=dtype, offset=84)['vertices'].astype(float)
        points = [list(map(float, line.split()[1:])) for line in data.decode().splitlines()
                  if line.lstrip().startswith('vertex ')]
        return np.asarray(points).reshape(-1, 3, 3)
    raise ValueError(f'Unsupported spawn collision mesh format: {path}')


@dataclass
class Obstacle:
    name: str
    transform: np.ndarray
    bounds: tuple
    mesh: object = None

    def world_bounds(self):
        points = _transform(_corners(*self.bounds), self.transform)
        return points.min(axis=0), points.max(axis=0)

    def overlaps(self, center, rotation, half):
        own_rotation = self.transform[:3, :3]
        if self.mesh is not None:
            return self.mesh.overlaps((center-self.transform[:3, 3])@own_rotation,
                                      own_rotation.T@rotation, half)
        low, high = self.bounds
        own_center = _transform((low+high)/2, self.transform)
        return _boxes_overlap(center, rotation, half, own_center, own_rotation, (high-low)/2)


class StaticSpawnScene:
    def __init__(self, world_sdf, resource_paths=(), expected_world=None):
        self.world_sdf = Path(world_sdf).resolve()
        self.resource_paths = tuple(dict.fromkeys(
            [self.world_sdf.parent/'models', *(Path(p).expanduser() for p in resource_paths if p)]))
        self._meshes = {}
        self.obstacles = []
        root = ET.parse(self.world_sdf).getroot()
        world = root.find('world')
        if world is None or (expected_world and world.get('name') != expected_world):
            raise ValueError(f'Spawn world SDF does not match world {expected_world!r}: {self.world_sdf}')
        self._walk(world, self.world_sdf.parent, np.eye(4), False, world.get('name'), ())
        bounds = [item.world_bounds() for item in self.obstacles]
        self._low = np.array([item[0] for item in bounds]).reshape(-1, 3)
        self._high = np.array([item[1] for item in bounds]).reshape(-1, 3)

    def _resolve(self, uri, base):
        uri = unquote(uri.strip())
        parsed = urlparse(uri)
        if parsed.scheme == 'file':
            paths = [Path(parsed.path)]
        elif parsed.scheme in ('http', 'https'):
            parts = parsed.path.strip('/').split('/')
            if 'models' not in parts:
                raise ValueError(f'Unsupported Fuel resource: {uri}')
            model_index = parts.index('models')+1
            model = parts[model_index]
            cache = Path.home()/'.gz/fuel'/parsed.netloc/Path(*parts[1:model_index+1])
            paths = [folder/'model.sdf' for folder in sorted(cache.glob('*'), reverse=True)]
            paths.extend(root/model for root in self.resource_paths)
        elif parsed.scheme in ('model', 'package'):
            relative = uri.split('://', 1)[1]
            paths = [root/relative for root in self.resource_paths]
        elif not parsed.scheme:
            paths = [base/uri, *(root/uri for root in self.resource_paths)]
        else:
            raise ValueError(f'Unsupported spawn resource URI: {uri}')
        for path in paths:
            if path.is_dir():
                path = path/'model.sdf'
            if path.is_file():
                return path.resolve()
        raise ValueError(f'Spawn scene resource unavailable locally: {uri}')

    def _geometry(self, element, base):
        geometry = element.find('geometry')
        if geometry is None or len(geometry) != 1:
            raise ValueError('Missing/ambiguous spawn collision geometry')
        shape = geometry[0]
        kind = shape.tag
        if kind == 'plane':
            size = _numbers(shape.findtext('size'), 2)
            normal = _numbers(shape.findtext('normal', '0 0 1'), 3)
            if np.any(size <= 0) or np.linalg.norm(normal) < 1e-12:
                raise ValueError('Invalid collision plane')
            normal /= np.linalg.norm(normal)
            seed = np.array([1., 0., 0.] if abs(normal[0]) < .9 else [0., 1., 0.])
            tangent = seed-normal*np.dot(seed, normal)
            tangent /= np.linalg.norm(tangent)
            bitangent = np.cross(normal, tangent)
            corners = np.array([u*tangent*size[0]/2+v*bitangent*size[1]/2
                                for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            mesh = TriangleMesh(corners[np.array([[0, 1, 2], [0, 2, 3]])])
            return mesh.bounds, mesh
        if kind == 'mesh':
            if shape.find('submesh') is not None:
                raise ValueError('SDF submeshes need a resolved collision asset for spawn checks')
            path = self._resolve(shape.findtext('uri', ''), base)
            scale = _numbers(shape.findtext('scale', '1 1 1'), 3)
            if np.any(scale <= 0):
                raise ValueError('Need positive collision mesh scale')
            key = path, tuple(scale)
            if key not in self._meshes:
                self._meshes[key] = TriangleMesh(_mesh_triangles(path)*scale)
            mesh = self._meshes[key]
            return mesh.bounds, mesh
        if kind == 'box':
            size = _numbers(shape.findtext('size'), 3)
        elif kind in ('cylinder', 'capsule', 'sphere'):
            radius = float(shape.findtext('radius'))
            length = float(shape.findtext('length', str(radius*2)))
            size = np.array([radius*2, radius*2, length+(radius*2 if kind == 'capsule' else 0)])
        elif kind == 'ellipsoid':
            size = _numbers(shape.findtext('radii'), 3)*2
        else:
            raise ValueError(f'Unsupported spawn collision geometry: {kind}')
        if not np.isfinite(size).all() or np.any(size <= 0):
            raise ValueError('Need finite positive collision dimensions')
        return (-size/2, size/2), None

    def _walk(self, parent, base, transform, static, scope, stack, *, target=None, visuals=False):
        target = self.obstacles if target is None else target
        for model in parent.findall('model'):
            if model.get('placement_frame'):
                raise ValueError('Spawn checks require a resolved model placement_frame')
            pose = transform@pose_matrix(model.find('pose'))
            anchored = any(j.get('type') == 'fixed' and j.findtext('parent') == 'world'
                           for j in model.findall('joint'))
            fixed = static or _boolean(model.findtext('static', 'false')) or anchored
            name = scope+'::'+model.get('name', 'model')
            if fixed or visuals:
                for link in model.findall('link'):
                    link_pose = pose@pose_matrix(link.find('pose'))
                    shapes = link.findall('collision')+(link.findall('visual') if visuals else [])
                    for element in shapes:
                        bounds, mesh = self._geometry(element, base)
                        target.append(Obstacle(name+'::'+link.get('name', 'link')+'::'+element.get('name', 'geometry'),
                                               link_pose@pose_matrix(element.find('pose')), bounds, mesh))
            self._walk(model, base, pose, fixed, name, stack, target=target, visuals=visuals)
        for include in parent.findall('include'):
            if _boolean(include.get('merge', 'false')) or include.find('placement_frame') is not None:
                raise ValueError('Spawn checks require resolved, non-merged SDF includes')
            path = self._resolve(include.findtext('uri', ''), base)
            if path in stack:
                raise ValueError(f'Cyclic SDF include: {path}')
            root = ET.parse(path).getroot()
            model = root.find('model')
            if model is None:
                raise ValueError(f'Missing included SDF model: {path}')
            for key in ('pose', 'static'):
                override = include.find(key)
                if override is not None:
                    old = model.find(key)
                    if old is not None:
                        model.remove(old)
                    model.append(ET.fromstring(ET.tostring(override)))
            if include.findtext('name'):
                model.set('name', include.findtext('name'))
            self._walk(root, path.parent, transform, static, scope, (*stack, path),
                       target=target, visuals=visuals)

    def vessel_bounds(self, sdf, base=None):
        target = []
        self._walk(ET.fromstring(sdf), Path(base or self.world_sdf.parent), np.eye(4),
                   False, 'vessel', (), target=target, visuals=True)
        if not target:
            raise ValueError('Vessel has no placement geometry')
        bounds = [shape.world_bounds() for shape in target]
        return np.min([b[0] for b in bounds], axis=0), np.max([b[1] for b in bounds], axis=0)

    def check(self, x, y, yaw, z, bounds, margin=2., vertical_margin=.25):
        values = np.array([x, y, yaw, z, margin, vertical_margin])
        low, high = (np.asarray(value, dtype=float) for value in bounds)
        if (not np.isfinite(values).all() or not np.isfinite([low, high]).all()
                or np.any(high <= low) or min(margin, vertical_margin) < 0):
            raise ValueError('Invalid physical vessel placement envelope')
        pose = pose_matrix(ET.fromstring(f'<pose>{x} {y} {z} 0 0 {yaw}</pose>'))
        rotation = pose[:3, :3]
        center = _transform((low+high)/2, pose)
        half = (high-low)/2+np.array([margin, margin, vertical_margin])
        extent = np.abs(rotation)@half
        candidates = np.flatnonzero(np.all(self._low <= center+extent, axis=1)
                                   & np.all(self._high >= center-extent, axis=1))
        for index in candidates:
            obstacle = self.obstacles[index]
            if obstacle.overlaps(center, rotation, half):
                raise ValueError(f'Vessel overlaps static scene obstacle: {obstacle.name}')


def resource_paths(package, extra=()):
    """Same local model roots as the simulator; never fetch missing Fuel assets."""
    package = Path(package)
    return [package/'worlds/models', package/'description/models', package.parent, *extra,
            *(Path(p)/'share' for p in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if p),
            *(Path(p) for key in ('GZ_SIM_RESOURCE_PATH', 'SDF_PATH')
              for p in os.environ.get(key, '').split(os.pathsep) if p)]
