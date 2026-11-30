"""M10 assembly regressions: evaluate deployed mesh and sensor/device configuration."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml
import pytest
PACKAGE=Path(__file__).resolve().parents[1]
MODEL=PACKAGE/'description/models/M10-Base'
BRINGUP=PACKAGE.parents[1]/'usv_bringup'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}

def mesh_triangles():
    import json
    paths=[(MODEL/'mesh/M10_body.dae',np.zeros(3))]
    if (MODEL/'M10_assembly.json').exists():
        parts=json.loads((MODEL/'M10_assembly.json').read_text())['parts']
        paths=[(MODEL/p['file'],np.array(p['origin'])) for p in parts]
    out={}
    for path,offset in paths:
        out.update(read_mesh_triangles(path,offset))
    return out

def read_mesh_triangles(path,offset):
    root=ET.parse(path).getroot()
    out={}
    for g in root.findall('.//c:geometry',NS):
        mesh=g.find('c:mesh',NS)
        source=mesh.find('c:vertices/c:input',NS).get('source')[1:]
        arr=mesh.find(f"c:source[@id='{source}']/c:float_array",NS)
        vertices=np.fromstring(arr.text,sep=' ').reshape(-1,3)
        tris=[]
        for tri in mesh.findall('c:triangles',NS):
            stride=max(int(i.get('offset','0')) for i in tri.findall('c:input',NS))+1
            f=np.fromstring(tri.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,3,stride)[:,:,0]
            tris.append(vertices[f]+offset)
        out[g.get('name')]=np.concatenate(tris)
    return out

def highest_surface_below(tris,point):
    p=np.array(point);a=tris[:,0];u=tris[:,1]-a;v=tris[:,2]-a
    det=u[:,0]*v[:,1]-u[:,1]*v[:,0]
    good=np.abs(det)>1e-10;a=a[good];u=u[good];v=v[good];det=det[good]
    d=p[:2]-a[:,:2];s=(d[:,0]*v[:,1]-d[:,1]*v[:,0])/det;t=(u[:,0]*d[:,1]-u[:,1]*d[:,0])/det
    z=a[:,2]+s*u[:,2]+t*v[:,2]
    z=z[(s>=-1e-6)&(t>=-1e-6)&(s+t<=1+1e-6)&(z<=p[2]+.005)]
    return float(z.max()) if len(z) else -1000


def test_m10_sensor_housings_have_physical_mounts():
    cfg=yaml.safe_load((BRINGUP/'config/simulation/ccs_config_m10.yaml').read_text())['robot_1']
    triangles=np.concatenate(list(mesh_triangles().values()))
    gaps={}
    for sensor in cfg['sensors']:
        if sensor['name'] not in ['front_cam','left_cam','right_cam','front_lidar','mari_radar','mmwave_front']:continue
        point=np.array(sensor['xyz'])
        if sensor['parent_link']!='base_link':
            import json
            assembly=json.loads((MODEL/'M10_assembly.json').read_text())
            point+=np.array(assembly['frames'][sensor['parent_link']])
        gap=point[2]-highest_surface_below(triangles,point)
        # Sensor local origin is its fixture datum; a visible bracket must meet it.
        if gap>.16:gaps[sensor['name']]=round(gap,3)
    assert not gaps,f'Unsupported sensor mounting gaps (m): {gaps}'


def test_m10_rescue_rings_are_on_the_aft_sides():
    meshes=mesh_triangles();rings=[t for name,t in meshes.items() if name.startswith('Orange_lifebuoy')]
    assert len(rings)==2
    for tri in rings:
        center=(tri.reshape(-1,3).max(0)+tri.reshape(-1,3).min(0))/2
        assert center[0]<-1.,f'Rescue ring is still in the open cabin-side gap: {center}'


def test_m10_retains_voice_operated_devices():
    cfg=yaml.safe_load((BRINGUP/'config/simulation/ccs_config_m10.yaml').read_text())['robot_1']
    assert cfg['vessel_devices']['enabled'] is True
    assert cfg['vessel_devices']['thruster_tilt_enabled'] is True
    text=(PACKAGE/'description/urdf/m10_no_battery.urdf.xacro').read_text()
    assert 'thruster_tilt_control' in text and 'mast_joint' in text


def test_foredeck_and_wheelhouse_share_a_noncollapsed_join():
    import json
    assembly=json.loads((MODEL/'M10_assembly.json').read_text())
    seam=assembly['foredeck_join']
    cabin=np.asarray(seam['cabin_edge']);deck=np.asarray(seam['deck_edge'])
    assert np.allclose(cabin,deck,atol=1e-6)
    assert np.linalg.norm(deck[1]-deck[0])>2., 'Foredeck join collapsed to the centerline'


def test_all_voice_lamp_commands_have_real_m10_fixtures():
    import json
    from usv_voice_control.protocol import COMMANDS
    assembly=json.loads((MODEL/'M10_assembly.json').read_text())
    available={name.removeprefix('light_').removesuffix('_link') for name in assembly['frames'] if name.startswith('light_')}
    required={cmd.light for cmd in COMMANDS.values() if cmd.kind=='light'}
    assert required <= available
    assert {'roof_left_front','roof_right_front','roof_left_rear','roof_right_rear','mast'} <= available


def test_outboard_shells_are_closed_and_in_joint_coordinates():
    for side in ['left','right']:
        root=ET.parse(MODEL/f'mesh/M10_{side}_engine.dae').getroot()
        all_vertices=[]
        for g in root.findall('.//c:geometry',NS):
            me=g.find('c:mesh',NS);source=me.find('c:vertices/c:input',NS).get('source')[1:]
            v=np.fromstring(me.find(f"c:source[@id='{source}']/c:float_array",NS).text,sep=' ').reshape(-1,3)
            tri=me.find('c:triangles',NS);stride=max(int(i.get('offset',0)) for i in tri.findall('c:input',NS))+1
            f=np.fromstring(tri.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,3,stride)[:,:,0]
            edges=np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]);_,counts=np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
            assert np.all(counts==2),g.get('name')+' has an open/collapsed shell'
            all_vertices.append(v)
        v=np.concatenate(all_vertices);extent=v.max(0)-v.min(0)
        assert .50<extent[0]<.85 and .25<extent[1]<.50 and 1.15<extent[2]<1.6
        assert -.35<(v[:,0].min()+v[:,0].max())/2<-.20  # Pivot is the front mounting pin.
        assert abs((v[:,1].min()+v[:,1].max())/2)<.02
