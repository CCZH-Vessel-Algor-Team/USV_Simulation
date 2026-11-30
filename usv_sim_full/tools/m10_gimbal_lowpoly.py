#!/usr/bin/env python3
"""Blender background: make M10-only low-poly derivatives of PX4 CGO3 STLs."""
import sys,json,struct,hashlib
from pathlib import Path
import numpy as np
import bpy,bmesh
root=Path(__file__).resolve().parents[1]/'description/models/px4_gimbal';dest=root/'meshes_lowpoly';dest.mkdir(exist_ok=True);records=[]
for source in sorted((root/'meshes').glob('*.stl')):
 bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
 raw=source.read_bytes();count=struct.unpack_from('<I',raw,80)[0]
 dt=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]);data=np.frombuffer(raw,dtype=dt,count=count,offset=84)
 vertices=data['v'].reshape(-1,3).copy()
 # The upstream STLs use a shared CAD datum. M10 derivatives are expressed
 # in the existing URDF joint frames so the arms and camera stay connected.
 source_center=(vertices.min(0)+vertices.max(0))/2
 local_center=np.array([0.,0.,-25.]) if 'vertical_arm' in source.name else (np.array([25.,0.,0.]) if 'horizontal_arm' in source.name else np.zeros(3))
 vertices += local_center-source_center
 me=bpy.data.meshes.new(source.stem);me.from_pydata(vertices.tolist(),[],np.arange(count*3).reshape(-1,3).tolist());me.update()
 bm=bmesh.new();bm.from_mesh(me);bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.0001);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free()
 ob=bpy.data.objects.new(source.stem,me);bpy.context.collection.objects.link(ob);bpy.context.view_layer.objects.active=ob;ob.select_set(True)
 mod=ob.modifiers.new('M10 silhouette budget','DECIMATE');mod.ratio=min(1.,1000/count);mod.use_collapse_triangulate=True;bpy.ops.object.modifier_apply(modifier=mod.name);ob.data.calc_loop_triangles()
 triangles=ob.data.loop_triangles;target=dest/source.name
 with target.open('wb') as f:
  f.write(b'M10 low-poly PX4 CGO3 derivative; source project BSD-3-Clause'.ljust(80,b'\0'));f.write(struct.pack('<I',len(triangles)))
  for tri in triangles:
   f.write(struct.pack('<12fH',*tri.normal,*[value for i in tri.vertices for value in ob.data.vertices[i].co],0))
 records.append(dict(file=source.name,source_sha256=hashlib.sha256(raw).hexdigest(),source_triangles=count,source_center_mm=source_center.tolist(),local_center_mm=local_center.tolist(),triangles=len(triangles),bytes=target.stat().st_size))
(dest/'metadata.json').write_text(json.dumps(dict(source='PX4 CGO3 meshes (BSD-3-Clause)',native_units='millimetres; URDF scale remains 0.001',parts=records),indent=2)+'\n')
print(json.dumps(records,indent=2),flush=True)
import os;sys.stdout.flush();os._exit(0)
