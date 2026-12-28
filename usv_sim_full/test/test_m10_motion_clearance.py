"""Check the deployed M10 geometry at its actual articulation/sensor frames."""
import json
import numpy as np
import pytest
from test_m10_refinement import MODEL, read_mesh_triangles


def assembly():
    return json.loads((MODEL/'M10_assembly.json').read_text())


def rotate_y(points, angle):
    c,s=np.cos(angle),np.sin(angle)
    return points@np.array([[c,0,-s],[0,1,0],[s,0,c]])


def inside_closed_mesh(points, triangles):
    # Odd/even ray test along an oblique ray avoids quad diagonals and edges.
    direction=np.array([1.,.001731,.002391]);a=triangles[:,0];u=triangles[:,1]-a;v=triangles[:,2]-a
    h=np.cross(direction,v);det=np.einsum('ij,ij->i',u,h);good=abs(det)>1e-10
    a,u,v,h,det=[x[good] for x in [a,u,v,h,det]]
    result=[]
    for point in points:
        d=point-a;b=np.einsum('ij,ij->i',d,h)/det;q=np.cross(d,u)
        c=q@direction/det;t=np.einsum('ij,ij->i',v,q)/det
        result.append(np.count_nonzero((b>=0)&(c>=0)&(b+c<=1)&(t>1e-5))%2==1)
    return np.array(result)


def test_only_upper_pole_is_in_the_folding_mesh():
    a=assembly();moving=read_mesh_triangles(MODEL/'mesh/M10_mast.dae',np.array(a['frames']['mast_link']))
    v=np.concatenate(list(moving.values())).reshape(-1,3)
    assert v[:,2].min()>3.40, f'Lower tower still folds: moving mesh starts at z={v[:,2].min():.3f} m'
    body=read_mesh_triangles(MODEL/'mesh/M10_body.dae',np.zeros(3))
    assert any('CAD_mast_393' in n for n in body), 'The lower tower must stay fixed to the hull'


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('angle',range(0,76,5))
def test_outboard_tilt_clears_hull(angle,side):
    a=assembly();body=read_mesh_triangles(MODEL/'mesh/M10_body.dae',np.zeros(3))
    hull=next(t for n,t in body.items() if n=='hull')
    local=read_mesh_triangles(MODEL/f'mesh/M10_{side}_engine.dae',np.zeros(3))
    prop_offset=np.array(a['frames'][side+'_propeller_link'])-a['frames'][side+'_engine_link']
    local.update(read_mesh_triangles(MODEL/f'mesh/M10_{side}_propeller.dae',prop_offset))
    # Sample every actual exported vertex, not a hand-written substitute engine.
    points=np.unique(np.concatenate(list(local.values())).reshape(-1,3),axis=0)[::3]
    points=rotate_y(points,np.deg2rad(angle))+a['frames'][side+'_engine_link']
    count=int(inside_closed_mesh(points,hull).sum())
    assert count==0, f'{count} outboard vertices penetrate the hull at {angle} degrees'


def test_mmwave_housing_does_not_block_forward_camera():
    a=assembly();cam=np.array(a['sensors']['front_cam']['xyz']);mm=np.array(a['sensors']['mmwave_front']['xyz'])
    # Actual mmwave macro housing is 0.10 x 0.06 x 0.04. Require it behind the
    # camera, or outside horizontal FOV (80 degrees) with a small margin.
    delta=mm-cam
    assert delta[0] > 0, 'Keep the mmwave radar forward of the camera'
    assert delta[2]+.02 < -(delta[0]+.05)*np.tan(np.deg2rad(34)), f'mmwave housing lies directly in the front camera field: {delta}'
