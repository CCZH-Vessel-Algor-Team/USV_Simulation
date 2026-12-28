#!/usr/bin/env python3
"""Extract individual M10 Rhino parts into a Blender-readable metre-coordinate cache. Requires rhino3dm and numpy."""
import sys,json,math
from pathlib import Path
import rhino3dm as R
import numpy as np
import argparse
ap=argparse.ArgumentParser();ap.add_argument('--source',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--native-info',type=Path,required=True);args=ap.parse_args()
source=args.source;doc=R.File3dm.Read(str(source));out=args.output;out.mkdir(parents=True,exist_ok=True)
meta=json.loads(args.native_info.read_text())
scale=meta['scale_factor']/1000.; xc=sum(meta['model_bbox_mm'][k][0] for k in ['min','max'])/2;zw=meta['waterline_model_z_mm']
records=[]
def chunks(o):
 g=o.Geometry;typ=type(g).__name__
 if typ=='Mesh': meshes=[(g,False)]
 elif typ=='Brep':meshes=[(f.GetMesh(R.MeshType.Render),f.OrientationIsReversed) for f in g.Faces]
 elif typ=='Extrusion':meshes=[(g.GetMesh(R.MeshType.Render),False)]
 else:return []
 result=[]
 for m,rev in meshes:
  if m is None or not len(m.Vertices):continue
  v=np.array([[p.X,p.Y,p.Z] for p in m.Vertices]);f=[]
  for a,b,c,d in m.Faces:
   f.append((a,b,c))
   if c!=d:f.append((a,c,d))
  f=np.asarray(f,dtype=np.int32).reshape(-1,3)
  if len(f)==0:continue
  if rev:f=f[:,[0,2,1]]
  result.append((v,f))
 return result
prop={'ad3fb901-8b0f-4270-90d8-a412f214ae26','49fa10fe-8ba8-4a70-b520-de5dd9c5ee93','4e6f9f05-9fa4-4652-b087-abb90745f193','3a89ff21-f5cf-486e-9ad9-4c2698f91ee9','12795611-4260-44f4-8180-5794d3b692a0','496d69c4-dfd5-406a-85e8-0f6cef7f39ff'}
for idx,o in enumerate(doc.Objects):
 data=chunks(o)
 if not data:continue
 vv=[];ff=[];base=0
 for v,f in data:vv.append(v);ff.append(f+base);base+=len(v)
 v=np.concatenate(vv);f=np.concatenate(ff);v=np.column_stack(((v[:,0]-xc)*scale,v[:,1]*scale,(v[:,2]-zw)*scale))
 lo=v.min(0);hi=v.max(0);layer=doc.Layers.FindIndex(o.Attributes.LayerIndex).FullPath
 if not (-5.7<((lo+hi)/2)[0]<5.1 and abs(((lo+hi)/2)[1])<1.7 and -.75<hi[2]<4.85):continue
 # Preserve the source hull, outboards, and external parts; record interiors for diagnosis.
 record=dict(index=idx,id=str(o.Attributes.Id),name=o.Attributes.Name,layer=layer,lo=lo.tolist(),hi=hi.tolist(),triangles=len(f),type=type(o.Geometry).__name__,propulsion=str(o.Attributes.Id) in prop)
 if idx==1913 or record['propulsion'] or hi[2]>.73:
  np.savez_compressed(out/f'{idx}.npz',v=v,f=f);record['mesh']=f'{idx}.npz'
 records.append(record)
(out/'objects.json').write_text(json.dumps(records,ensure_ascii=False,indent=2))
print('Retained records',len(records),'mesh files',len(list(out.glob('*.npz'))))
for rec in records:
 if rec['propulsion'] or ('mesh' in rec and rec['hi'][2]>2.2):print(json.dumps(rec,ensure_ascii=False))
