#!/usr/bin/env python3
"""Add runtime-gimbal preview to the M10 Blender source; never bake it into DAE."""
import sys,struct,os,shutil
from pathlib import Path
import numpy as np
import bpy
from mathutils import Vector
package=Path(__file__).resolve().parents[1];model=package/'description/models/M10-Base';cloud=package/'description/models/px4_gimbal/meshes_lowpoly'
blend=model/'M10_lowpoly.blend';backup=Path('/home/cc-liu/usv_ws_test/output/m10_gimbal_port/before/M10_lowpoly.blend')
if not backup.exists():shutil.copy2(blend,backup)
bpy.ops.wm.open_mainfile(filepath=str(blend))
for ob in list(bpy.data.objects):
 if ob.name.startswith('Preview_payload_gimbal'):bpy.data.objects.remove(ob,do_unlink=True)
material=bpy.data.materials.new('M10_gimbal_black');material.diffuse_color=(.04,.045,.05,1)
metal=bpy.data.materials.new('M10_gimbal_support');metal.diffuse_color=(.5,.55,.6,1)
for mat in [material,metal]:
 mat.use_nodes=True;mat.node_tree.nodes.clear();bsdf=mat.node_tree.nodes.new('ShaderNodeBsdfPrincipled');bsdf.inputs['Base Color'].default_value=mat.diffuse_color;bsdf.inputs['Roughness'].default_value=.4;output=mat.node_tree.nodes.new('ShaderNodeOutputMaterial');mat.node_tree.links.new(bsdf.outputs['BSDF'],output.inputs['Surface'])
origin=np.array([1.2,-.6,2.9])
for name,offset in [('mount',(0,0,0)),('vertical_arm',(0,0,-.05)),('horizontal_arm',(0,0,-.11)),('camera',(.11,0,-.13))]:
 path=cloud/f'cgo3_{name}_remeshed_v1.stl';raw=path.read_bytes();count=struct.unpack_from('<I',raw,80)[0];data=np.frombuffer(raw,np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]),count=count,offset=84)
 v=data['v'].reshape(-1,3)*.001+origin+offset;me=bpy.data.meshes.new('Preview_payload_gimbal_'+name);me.from_pydata(v.tolist(),[],np.arange(count*3).reshape(-1,3).tolist());me.materials.append(material);ob=bpy.data.objects.new(me.name,me);bpy.context.collection.objects.link(ob)
 for face in me.polygons:face.use_smooth=True
height=2.9-.025-2.3238541462218842
bpy.ops.mesh.primitive_cylinder_add(vertices=12,radius=.025,depth=height+.07,location=origin+[-.22,0,-.025-height/2+.035]);ob=bpy.context.object;ob.name='Preview_payload_gimbal_support';ob.data.materials.append(metal)
for name,center,size in [('foot',origin+[-.22,0,-.025-height+.01],(.18,.16,.02)),('pitch',origin+[.05,0,-.13],(.10,.08,.07))]:
 bpy.ops.mesh.primitive_cube_add(size=1,location=center);ob=bpy.context.object;ob.name='Preview_payload_gimbal_'+name;ob.scale=size;ob.data.materials.append(metal if name=='foot' else material)
bpy.ops.mesh.primitive_cylinder_add(vertices=12,radius=.018,depth=.22,location=origin+[-.11,0,.045],rotation=(0,np.pi/2,0));ob=bpy.context.object;ob.name='Preview_payload_gimbal_cantilever';ob.data.materials.append(metal)
bpy.ops.mesh.primitive_cylinder_add(vertices=12,radius=.012,depth=.05,location=origin+[0,0,-.025]);ob=bpy.context.object;ob.name='Preview_payload_gimbal_yaw_axle';ob.data.materials.append(metal)
bpy.context.preferences.filepaths.save_version=0;bpy.ops.wm.save_as_mainfile(filepath=str(blend))
scene=bpy.context.scene;camera=scene.camera;camera.location=(3.5,-4.7,3.6);camera.rotation_euler=(Vector((1.2,-.6,2.75))-camera.location).to_track_quat('-Z','Y').to_euler();camera.data.type='ORTHO';camera.data.ortho_scale=1.5
scene.cycles.samples=24;scene.render.resolution_x=1280;scene.render.resolution_y=900;scene.render.filepath=str(model/'M10_gimbal_detail.png');bpy.ops.render.render(write_still=True)
print('Saved M10 runtime-gimbal preview',flush=True);sys.stdout.flush();os._exit(0)
