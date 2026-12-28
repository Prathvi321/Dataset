"""CAD-frame arrays in mm, labelled per triangle. One continuous input in degrees."""
import numpy as np
from functools import lru_cache
from verify_geometry import read,M,D
from kinematics import transform,wheel_angle_rad
@lru_cache(None)
def data(exploded):
    return read(M/('assembly_exploded.glb' if exploded else 'assembly_full.glb'))
def load(driver_angle_deg=0.,exploded=False):
    if exploded and driver_angle_deg:raise ValueError('The inspection layout is static.')
    doc,mesh=data(exploded)
    vv=[];ff=[];ids=[];sem=[];offset=0
    for a in doc['nodes'][1:]:
        info=a['extras']
        v,f=mesh[info['part_ref']]
        pos,q=transform(a['translation'],info['motion_group'],driver_angle_deg)
        z,w=q[2:];c=1-2*z*z;s=2*z*w
        vv.append(v.astype('d')@np.array([[c,s,0],[-s,c,0],[0,0,1]])+pos)
        ff.append(f.astype('i4')+offset);offset+=len(v)
        ids.append(np.full(len(f),info['mask_id'],dtype='u1'))
        sem.append(np.full(len(f),info['part_number'],dtype='u1'))
    return tuple(map(np.concatenate,(vv,ff,sem,ids)))
if __name__=='__main__':
    for a in [-90,-45,0,45,179.9,180,180.1,360,720,1350]:
        v,f,s,i=load(a)
        assert len(np.unique(i))==21 and len(np.unique(s))==14
        print(a,np.degrees(wheel_angle_rad(a)),len(f))
    assert np.isclose(wheel_angle_rad(180),wheel_angle_rad(179.9))
    assert np.isclose(wheel_angle_rad(1440),-2*np.pi)
