#!/usr/bin/env python3
"""Blender 5.x CAD retopology, reference-photo palette, DAE and editable BLEND.
Run: blender --background --python this_file -- --source original.dae --output MODEL_DIR
The original source is never modified. No add-ons or third-party Python packages needed.
"""
import argparse, json, math, sys, time, xml.etree.ElementTree as ET
from pathlib import Path
import bpy, bmesh
import numpy as np
from mathutils import Vector

args=argparse.ArgumentParser()
args.add_argument('--source',type=Path,required=True)
args.add_argument('--output',type=Path,required=True)
a=args.parse_args(sys.argv[sys.argv.index('--')+1:])
t0=time.time(); a.output.mkdir(parents=True,exist_ok=True)
bpy.ops.object.select_all(action='SELECT'); bpy.ops.object.delete(use_global=False)
# Opaque tinted glazing avoids costly transparency sorting in Gazebo cameras.
palette={'hull':(.88,.91,.93), 'superstructure':(.94,.95,.94),
 'glass':(.025,.16,.22), 'deck':(.43,.49,.51), 'hardware':(.65,.71,.73),
 'mast':(.93,.94,.92), 'electronics':(.85,.88,.87), 'light':(.9,.06,.025),
 'propulsion':(.035,.045,.055), 'rubber':(.018,.023,.028),
 'rescue_orange':(1,.12,.012),'blue_marking':(.015,.13,.48)}
mats={}
for name,c in palette.items():
 m=bpy.data.materials.new(name); m.diffuse_color=(*c,1); m.use_nodes=True
 m.node_tree.nodes.clear()
 bs=m.node_tree.nodes.get('Principled BSDF')
 if bs is None:
  bs=m.node_tree.nodes.new('ShaderNodeBsdfPrincipled'); outnode=m.node_tree.nodes.new('ShaderNodeOutputMaterial'); m.node_tree.links.new(bs.outputs['BSDF'],outnode.inputs['Surface'])
 bs.inputs['Base Color'].default_value=(*c,1)
 bs.inputs['Roughness'].default_value=.23 if name=='glass' else .48
 bs.inputs['Metallic'].default_value=.55 if name=='hardware' else .0
 mats[name]=m
ns={'c':'http://www.collada.org/2005/11/COLLADASchema'}
root=ET.parse(a.source).getroot()
budgets={'hull':2600,'superstructure':6500,'glass':340,'hardware':6500,
 'propulsion':2400,'electronics':1400,'deck':1800,'mast':500,'light':200}
stats=[]; vessel=[]
for geo in root.findall('.//c:geometry',ns):
 name=geo.get('id').removesuffix('-mesh'); mesh=geo.find('c:mesh',ns)
 sources={s.get('id'):np.fromstring(s.find('c:float_array',ns).text,sep=' ').reshape(-1,3) for s in mesh.findall('c:source',ns)}
 vertices=mesh.find('c:vertices/c:input',ns).get('source')[1:]; v=sources[vertices]
 tri=mesh.find('c:triangles',ns); inputs=tri.findall('c:input',ns)
 stride=max(int(i.get('offset',0)) for i in inputs)+1
 off=int(next(i for i in inputs if i.get('semantic')=='VERTEX').get('offset',0))
 f=np.fromstring(tri.find('c:p',ns).text,sep=' ',dtype=np.int32).reshape(-1,3,stride)[:,:,off]
 # Quantized weld and remove both reversed and repeated CAD faces before Blender.
 _,idx,inv=np.unique(np.round(v/0.0002).astype(np.int64),axis=0,return_index=True,return_inverse=True)
 v=v[idx]; f=inv[f]; good=(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,0]!=f[:,2]); f=f[good]
 _,idx=np.unique(np.sort(f,axis=1),axis=0,return_index=True); f=f[np.sort(idx)]
 me=bpy.data.meshes.new(name); me.from_pydata(v.tolist(),[],f.tolist()); me.update()
 ob=bpy.data.objects.new(name,me); bpy.context.collection.objects.link(ob); bpy.context.view_layer.objects.active=ob; ob.select_set(True)
 bm=bmesh.new(); bm.from_mesh(me)
 bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.0003)
 bmesh.ops.dissolve_degenerate(bm,edges=list(bm.edges),dist=.00005)
 bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
 bm.to_mesh(me); bm.free()
 # Planar CAD tessellation becomes large polygons; curved parts use QEM.
 mod=ob.modifiers.new('Planar retopology','DECIMATE'); mod.decimate_type='DISSOLVE'; mod.angle_limit=math.radians(1)
 bpy.ops.object.modifier_apply(modifier=mod.name)
 me.calc_loop_triangles(); count=len(me.loop_triangles)
 if count>budgets[name]:
  mod=ob.modifiers.new('Silhouette budget','DECIMATE'); mod.ratio=budgets[name]/count; mod.use_collapse_triangulate=True
  bpy.ops.object.modifier_apply(modifier=mod.name)
 me=ob.data
 # Recalculate outward normals. Flat panels remain flat; rounded hull/engines smooth.
 bm=bmesh.new(); bm.from_mesh(me); bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces)); bm.to_mesh(me); bm.free()
 me.materials.append(mats[name])
 for poly in me.polygons: poly.use_smooth=(name in {'hull','propulsion','electronics','light','hardware'})
 me.calc_loop_triangles()
 stats.append({'group':name,'source_triangles':int(tri.get('count')),'triangles':len(me.loop_triangles),'objects':1})
 vessel.append(ob); ob.select_set(False)
 print('RETOPOLOGY',name,stats[-1],flush=True)
# Rebuild the hull as clean station rings, instead of retaining noisy repaired CAD triangles.
source_hull=next(g for g in root.findall('.//c:geometry',ns) if g.get('id')=='hull-mesh')
hv0=np.fromstring(source_hull.find('.//c:float_array',ns).text,sep=' ').reshape(-1,3)
hf0=np.fromstring(source_hull.find('.//c:p',ns).text,sep=' ',dtype=np.int32).reshape(-1,3,2)[:,:,0]
ht=hv0[hf0]; rings=[]; sheer=[]
def convex(points):
 pts=sorted(set(tuple(p) for p in points))
 def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
 lower=[]; upper=[]
 for p in pts:
  while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
  lower.append(p)
 for p in reversed(pts):
  while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
  upper.append(p)
 return lower[:-1]+upper[:-1]
for x in np.linspace(-4.998,4.998,35):
 ts=ht[(ht[:,:,0].min(1)<=x)&(ht[:,:,0].max(1)>=x)]; cuts=[]
 for tri in ts:
  for j in range(3):
   b,c=tri[j],tri[(j+1)%3]
   if (b[0]<=x<c[0]) or (c[0]<=x<b[0]):cuts.append((b+(c-b)*((x-b[0])/(c[0]-b[0])))[1:])
 poly=convex(cuts); zmin=min(p[1] for p in poly); zmax=max(p[1] for p in poly)
 def width(z):
  yy=[]
  for j,p in enumerate(poly):
   q=poly[(j+1)%len(poly)]
   if min(p[1],q[1])-1e-8<=z<=max(p[1],q[1])+1e-8 and abs(q[1]-p[1])>1e-9:
    yy.append(p[0]+(q[0]-p[0])*(z-p[1])/(q[1]-p[1]))
  return (max(yy)-min(yy))/2 if yy else 0
 levels=[zmin+(zmax-zmin)*t for t in [0,.10,.25,.40,.55,.72,.86,1]]
 ring=[(float(x),width(z),float(z)) for z in levels]
 ring += [(float(x),-width(z),float(z)) for z in reversed(levels)]
 rings.append(ring); sheer.append((float(x),width(zmax-1e-5),float(zmax)))
verts=[p for ring in rings for p in ring]; n=len(rings[0]); faces=[]
for k in range(len(rings)-1):
 for j in range(n):faces.append((k*n+j,(k+1)*n+j,(k+1)*n+(j+1)%n,k*n+(j+1)%n))
faces.extend([tuple(reversed(range(n))),tuple((len(rings)-1)*n+j for j in range(n))])
old=bpy.data.objects['hull']; vessel.remove(old); bpy.data.objects.remove(old,do_unlink=True)
def mesh_object(name,verts,faces,material):
 me=bpy.data.meshes.new(name); me.from_pydata(verts,[],faces);me.materials.append(mats[material]);me.update()
 bm=bmesh.new();bm.from_mesh(me);bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.00001);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free()
 ob=bpy.data.objects.new(name,me);bpy.context.collection.objects.link(ob);vessel.append(ob);return ob
hull=mesh_object('hull',verts,faces,'hull')
for p in hull.data.polygons:p.use_smooth=True
# Remove exposed CAD fabrication ribs and the old perforated cabin surfaces.
ob=bpy.data.objects['superstructure'];bm=bmesh.new();bm.from_mesh(ob.data)
drop=[]
for face in bm.faces:
 c=face.calc_center_median()
 if (.3<c.x<2.95 and .74<c.z<1.92) or (c.z<.5):drop.append(face)
bmesh.ops.delete(bm,geom=drop,context='FACES');bm.to_mesh(ob.data);bm.free()
old=bpy.data.objects['glass'];vessel.remove(old);bpy.data.objects.remove(old,do_unlink=True)
# Closed low-poly wheelhouse and dark glazing. Dimensions follow original CAD envelope.
z0=.78; z1=1.91; xa=.40; xb=2.87; xta=.55; xtb=2.05; b0=1.12; b1=.90
cv=[(xa,-b0,z0),(xb,-b0,z0),(xb,b0,z0),(xa,b0,z0),(xta,-b1,z1),(xtb,-b1,z1),(xtb,b1,z1),(xta,b1,z1)]
mesh_object('Clean_wheelhouse',cv,[(0,3,2,1),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7),(4,5,6,7)],'superstructure')
for side in [-1,1]:
 def sidep(x,z):return (x,side*(b0+(b1-b0)*(z-z0)/(z1-z0)+.008),z)
 mesh_object('glass_side_'+str(side),[sidep(.73,1.20),sidep(2.50,1.20),sidep(2.09,1.77),sidep(.76,1.77)],[(0,1,2,3)],'glass')
 if side == -1:
  for yl,yh in [(-.81,-.035),(.035,.81)]:
   def frontp(y,z):return (xb+(xtb-xb)*(z-z0)/(z1-z0)+.012,y,z)
   mesh_object('glass_front', [frontp(yl,1.23),frontp(yh,1.23),frontp(yh*.88,1.78),frontp(yl*.88,1.78)],[(0,1,2,3)],'glass')
 # A simple blue stripe under the side window echoes the supplied photo.
 mesh_object('Blue_side_marking', [sidep(.75,1.02),sidep(1.5,1.02),sidep(1.5,1.12),sidep(.75,1.12)],[(0,1,2,3)],'blue_marking')
# Identify the CAD rescue rings for replacement with a 20 x 6 segment torus.
hardware=bpy.data.objects['hardware'];hardware.data.materials.append(mats['rescue_orange'])
for face in hardware.data.polygons:
 c=face.center
 if -.5<c.x<.5 and 1.30<c.z<2.05 and abs(c.y)>1.05:face.material_index=1

# Delete dense CAD rescue rings; the low-poly replacements below preserve one per side.
bm=bmesh.new();bm.from_mesh(hardware.data)
bmesh.ops.delete(bm,geom=[f for f in bm.faces if f.material_index==1],context='FACES')
bmesh.ops.delete(bm,geom=[v for v in bm.verts if not v.link_faces],context='VERTS')
bm.to_mesh(hardware.data);bm.free()
# Read hull sheer from CAD cross sections; black rubrail follows its existing shape.
hull=bpy.data.objects['hull']; hv=np.array([v.co[:] for v in hull.data.vertices])
def tube(name,points,r,material,sides=6):
 verts=[]; faces=[]
 for k,p in enumerate(points):
  tangent=Vector(points[min(k+1,len(points)-1)])-Vector(points[max(k-1,0)])
  tangent.normalize(); n=tangent.cross(Vector((0,0,1))).normalized(); b=tangent.cross(n).normalized()
  for j in range(sides): verts.append(Vector(p)+r*(math.cos(j*2*math.pi/sides)*n+math.sin(j*2*math.pi/sides)*b))
 for k in range(len(points)-1):
  for j in range(sides): faces.append((k*sides+j,k*sides+(j+1)%sides,(k+1)*sides+(j+1)%sides,(k+1)*sides+j))
 faces.extend([tuple(reversed(range(sides))),tuple((len(points)-1)*sides+j for j in range(sides))])
 me=bpy.data.meshes.new(name); me.from_pydata(verts,[],faces); me.materials.append(mats[material]); me.update()
 ob=bpy.data.objects.new(name,me); bpy.context.collection.objects.link(ob); vessel.append(ob); return ob
for side in [-1,1]:
 pts=[(x,side*y,z+.015) for x,y,z in sheer]
 tube('Black_fender_'+str(side),pts,.055,'rubber',8)
# Photo's orange rescue ring and fenders: deliberately low polygon accessories.
for side in [-1,1]:
 bpy.ops.mesh.primitive_torus_add(major_radius=.27,minor_radius=.065,major_segments=20,minor_segments=6,
  location=(.08,side*1.22,1.70),rotation=(math.pi/2,0,0))
 ob=bpy.context.object;ob.name='Orange_lifebuoy';ob.data.materials.append(mats['rescue_orange']);vessel.append(ob)
 for x in [-2.5,3.05]:
  bpy.ops.mesh.primitive_uv_sphere_add(segments=10,ring_count=6,radius=1,location=(x,side*(1.23 if x<0 else 1.02),.30))
  ob=bpy.context.object; ob.name='Orange_fender'; ob.scale=(.13,.13,.36); ob.data.materials.append(mats['rescue_orange']); vessel.append(ob)
# Separate painted rescue rings into their own export object to preserve material indices.
bpy.ops.object.select_all(action='DESELECT')
bpy.context.view_layer.objects.active=hardware;hardware.select_set(True)
before=set(bpy.data.objects);bpy.ops.object.mode_set(mode='EDIT');bpy.ops.mesh.select_all(action='SELECT');bpy.ops.mesh.separate(type='MATERIAL');bpy.ops.object.mode_set(mode='OBJECT')
for ob in set(bpy.data.objects)-before:
 if ob.type=='MESH':vessel.append(ob)
for ob in vessel:
 # Separate-generated material lists may retain unused slots; keep only used material.
 if ob.name.startswith('hardware'):
  used=ob.data.materials[ob.data.polygons[0].material_index] if len(ob.data.polygons) else mats['hardware']
  ob.data.materials.clear();ob.data.materials.append(used)
  for face in ob.data.polygons:face.material_index=0
bpy.context.view_layer.update()

# DAE exporter uses Blender's evaluated triangle normals/materials (no removed COLLADA add-on).
NS='http://www.collada.org/2005/11/COLLADASchema'; ET.register_namespace('',NS)
def el(parent,tag,attrs=None,text=None):
 e=ET.SubElement(parent,'{'+NS+'}'+tag,attrs or {}); e.text=text; return e
out=ET.Element('{'+NS+'}COLLADA',version='1.4.1'); asset=el(out,'asset'); el(el(asset,'contributor'),'authoring_tool',text='Blender '+bpy.app.version_string+' M10 retopology'); el(asset,'unit',{'name':'meter','meter':'1'}); el(asset,'up_axis',text='Z_UP')
effects=el(out,'library_effects'); materials=el(out,'library_materials')
for name,c in palette.items():
 eff=el(effects,'effect',{'id':name+'-effect'}); tech=el(el(eff,'profile_COMMON'),'technique',{'sid':'common'}); ph=el(tech,'phong')
 el(el(ph,'ambient'),'color',text='0.08 0.08 0.08 1'); el(el(ph,'diffuse'),'color',text=' '.join(map(str,(*c,1)))); el(el(ph,'specular'),'color',text='0.25 0.25 0.25 1'); el(el(ph,'shininess'),'float',text='48' if name=='glass' else '14')
 mat=el(materials,'material',{'id':name+'-material','name':name}); el(mat,'instance_effect',{'url':'#'+name+'-effect'})
geos=el(out,'library_geometries'); vs=el(el(out,'library_visual_scenes'),'visual_scene',{'id':'Scene','name':'Scene'}); total=0
for i,ob in enumerate(vessel):
 me=ob.data; me.calc_loop_triangles(); mat=me.materials[0].name; gid='m10_'+str(i)
 verts=[ob.matrix_world @ v.co for v in me.vertices]; normals=[]; faces=[]
 for t in me.loop_triangles:
  faces.append(tuple(t.vertices)); normals.append([tuple(me.corner_normals[l].vector) for l in t.loops])
 # thin CAD parts render on both sides, at low cost; never duplicate hull or engines.
 if ob.name in {'superstructure','deck','hardware','mast','electronics'} or ob.name.startswith(('glass','Blue_','hardware.')):
  faces2=[tuple(reversed(f)) for f in faces]; faces+=faces2; normals += [[tuple(-x for x in n) for n in reversed(ns)] for ns in normals]
 total+=len(faces); mesh=el(el(geos,'geometry',{'id':gid,'name':ob.name}),'mesh')
 for suffix,data in [('positions',verts),('normals',[n for ns in normals for n in ns])]:
  sid=gid+'-'+suffix; s=el(mesh,'source',{'id':sid}); flat=[float(x) for row in data for x in row]
  el(s,'float_array',{'id':sid+'-array','count':str(len(flat))},' '.join(format(x,'.6g') for x in flat))
  acc=el(el(s,'technique_common'),'accessor',{'source':'#'+sid+'-array','count':str(len(data)),'stride':'3'})
  for axis in 'XYZ': el(acc,'param',{'name':axis,'type':'float'})
 ve=el(mesh,'vertices',{'id':gid+'-vertices'}); el(ve,'input',{'semantic':'POSITION','source':'#'+gid+'-positions'})
 tr=el(mesh,'triangles',{'count':str(len(faces)),'material':mat}); el(tr,'input',{'semantic':'VERTEX','source':'#'+gid+'-vertices','offset':'0'}); el(tr,'input',{'semantic':'NORMAL','source':'#'+gid+'-normals','offset':'1'})
 el(tr,'p',text=' '.join(str(x) for j,f in enumerate(faces) for k,v in enumerate(f) for x in (v,j*3+k)))
 node=el(vs,'node',{'id':gid+'-node','name':ob.name}); inst=el(node,'instance_geometry',{'url':'#'+gid}); el(el(el(inst,'bind_material'),'technique_common'),'instance_material',{'symbol':mat,'target':'#'+mat+'-material'})
el(el(out,'scene'),'instance_visual_scene',{'url':'#Scene'})
dae=a.output/'mesh/M10_body.dae'; dae.parent.mkdir(exist_ok=True); ET.ElementTree(out).write(dae,encoding='utf-8',xml_declaration=True)
info_path=a.output/'M10_export_info.json'
if not info_path.exists(): info_path=a.source.parent/'M10_export_info.json'
info=json.loads(info_path.read_text()); info.setdefault('original_export',dict(triangle_count=info['triangle_count'],dae_bytes=info['dae_bytes'])); info.update(triangle_count=total,dae_bytes=dae.stat().st_size,groups=[dict(group=ob.name,objects=1,triangles=len(ob.data.loop_triangles)) for ob in vessel],blender_version=bpy.app.version_string,workflow='Blender station-ring hull and closed wheelhouse redraw; CAD accessory planar retopology/QEM; photo palette',export_seconds=round(time.time()-t0,2))
(a.output/'M10_export_info.json').write_text(json.dumps(info,ensure_ascii=False,indent=2)+'\n'); print('FINAL',total,dae.stat().st_size,flush=True)

# Neutral studio renders; camera faces the CAD's starboard side and forward cabin.
world=bpy.data.worlds.new('Studio'); bpy.context.scene.world=world; world.use_nodes=True; world.node_tree.nodes.clear()
bg=world.node_tree.nodes.new('ShaderNodeBackground'); wo=world.node_tree.nodes.new('ShaderNodeOutputWorld'); world.node_tree.links.new(bg.outputs[0],wo.inputs[0])
bg.inputs[0].default_value=(.32,.39,.46,1); bg.inputs[1].default_value=.5
for loc,power,size in [((2,-7,10),2200,8),((-5,4,7),1800,7),((7,3,4),1000,5)]:
 bpy.ops.object.light_add(type='AREA',location=loc); ob=bpy.context.object; ob.data.energy=power; ob.data.shape='DISK'; ob.data.size=size; ob.rotation_euler=(Vector((0,0,1.5))-ob.location).to_track_quat('-Z','Y').to_euler()
bpy.ops.object.camera_add(location=(12,-17,10)); cam=bpy.context.object; cam.rotation_euler=(Vector((0,0,1.4))-cam.location).to_track_quat('-Z','Y').to_euler(); cam.data.type='ORTHO'; cam.data.ortho_scale=13
scene=bpy.context.scene; scene.camera=cam; scene.render.engine='CYCLES'; scene.cycles.samples=32; scene.render.resolution_x=1500; scene.render.resolution_y=900; scene.render.resolution_percentage=100
scene.view_settings.view_transform='AgX'; scene.render.image_settings.file_format='PNG'; scene.render.filepath=str(a.output/'M10_preview.png')
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(a.output/'M10_lowpoly.blend'))
bpy.ops.render.render(write_still=True)
cam.location=(0,-18,4.2); cam.rotation_euler=(Vector((0,0,1.4))-cam.location).to_track_quat('-Z','Y').to_euler(); scene.render.filepath=str(a.output/'M10_side.png'); bpy.ops.render.render(write_still=True)

# Exit without PipeWire audio teardown on this workstation (all files saved above).
import os
sys.stdout.flush(); sys.stderr.flush(); os._exit(0)
