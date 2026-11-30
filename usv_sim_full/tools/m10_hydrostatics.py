#!/usr/bin/env python3
"""Integrate closed M10 hull triangles below design waterline, SI units.
Only Python+NumPy. Waterplane uses a convex outline; applicable to this monohull.
"""
import argparse,json,math,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}
def hull_mesh(path):
 r=ET.parse(path).getroot()
 g=next(g for g in r.findall('.//c:geometry',NS) if g.get('name')=='hull' or g.get('id')=='hull-mesh')
 v=np.fromstring(g.find('.//c:float_array',NS).text,sep=' ').reshape(-1,3)
 tr=g.find('.//c:triangles',NS); stride=max(int(i.get('offset','0')) for i in tr.findall('c:input',NS))+1
 f=np.fromstring(tr.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,3,stride)[:,:,0]
 return v,f

def hydrostatics(path):
 path=Path(path)
 assembly_path=path.parent.parent/'M10_assembly.json'
 dimensions=json.loads(assembly_path.read_text())['dimensions'] if assembly_path.exists() else {}
 reference_length=dimensions.get('length_m',10.0);reference_draft=dimensions.get('full_load_draft_m',.65)
 v,f=hull_mesh(path); clipped=[]; cuts=[]
 for tri in v[f]:
  poly=[]
  for j in range(3):
   b=tri[j]; c=tri[(j+1)%3]
   if b[2]<=0:poly.append(b)
   if (b[2]<0<c[2]) or (c[2]<0<b[2]):
    p=b+(c-b)*(-b[2]/(c[2]-b[2])); poly.append(p); cuts.append(p[:2])
  for j in range(1,len(poly)-1):clipped.append([poly[0],poly[j],poly[j+1]])
 t=np.array(clipped); dv=np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2]))/6
 vol=dv.sum(); cb=np.sum(t.sum(1)/4*dv[:,None],axis=0)/vol
 pts=sorted(set(map(tuple,np.round(cuts,6))))
 def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
 lower=[]; upper=[]
 for p in pts:
  while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
  lower.append(p)
 for p in reversed(pts):
  while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
  upper.append(p)
 p=np.array(lower[:-1]+upper[:-1]); q=np.roll(p,-1,axis=0); c=p[:,0]*q[:,1]-q[:,0]*p[:,1]; area=c.sum()/2
 cf=((p+q)*c[:,None]).sum(0)/(6*area)
 ix=np.sum((p[:,1]**2+p[:,1]*q[:,1]+q[:,1]**2)*c)/12-area*cf[1]**2
 iy=np.sum((p[:,0]**2+p[:,0]*q[:,0]+q[:,0]**2)*c)/12-area*cf[0]**2
 length=.95*reference_length; chord=area/length
 # Segment volume and heave stiffness match CAD displacement and waterplane area.
 def segment(r):
  d=r-math.sqrt(max(0,r*r-(chord/2)**2))
  return r*r*math.acos((r-d)/r)-(r-d)*math.sqrt(max(0,2*r*d-d*d)),d
 lo=chord/2; hi=20
 for _ in range(80):
  mid=(lo+hi)/2
  if segment(mid)[0]>abs(vol)/length:lo=mid
  else:hi=mid
 radius=(lo+hi)/2; _,depth=segment(radius)
 return dict(submerged_volume_m3=abs(float(vol)),center_buoyancy_m=cb.tolist(),waterplane_area_m2=float(area),
  center_flotation_m=cf.tolist(),waterplane_Ixx_m4=float(ix),waterplane_Iyy_m4=float(iy),
  density_kg_m3=1025.,displacement_kg=abs(float(vol))*1025,
  surface_length_m=length,surface_radius_m=radius,sample_depth_m=depth,
  sample_x_std_m=math.sqrt(iy/area),sample_y_std_m=math.sqrt(ix/area),
  waterplane_method='convex hull of CAD waterline intersections',reference_length_m=reference_length,reference_draft_m=reference_draft,
  note=f'Geometric displacement at draft {reference_draft} m; register tonnages are not mass; no measured loading/CG or sea trials.')
if __name__=='__main__':
 ap=argparse.ArgumentParser(); ap.add_argument('mesh',type=Path); ap.add_argument('--output',type=Path); a=ap.parse_args()
 result=hydrostatics(a.mesh); txt=json.dumps(result,ensure_ascii=False,indent=2)+'\n'; print(txt)
 if a.output:a.output.write_text(txt)
