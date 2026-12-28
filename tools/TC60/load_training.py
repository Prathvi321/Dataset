"""CAD-frame arrays in mm, labelled per triangle. One continuous input in degrees."""
import numpy as np
from functools import lru_cache
from verify_geometry import read,M,D
from kinematics import transform,state
from scipy.spatial.transform import Rotation
@lru_cache(None)
def data(exploded):
    return read(M/('assembly_exploded.glb' if exploded else 'assembly_full.glb'))
def load(driver_angle_deg=0.,exploded=False):
    if not 0 <= driver_angle_deg <= 75:raise ValueError("Commanded handle angle must be between 0 and 75 degrees.")
    if exploded and driver_angle_deg:raise ValueError('The inspection layout is static.')
    doc,mesh=data(exploded)
    vv=[];ff=[];ids=[];sem=[];offset=0
    for a in doc['nodes'][1:]:
        info=a['extras']
        v,f=mesh[info['part_ref']]
        pos,q=transform(a['translation'],info['motion_group'],driver_angle_deg,a['rotation'])
        vv.append(v.astype('d')@Rotation.from_quat(q).as_matrix().T+pos)
        ff.append(f.astype('i4')+offset);offset+=len(v)
        ids.append(np.full(len(f),info['mask_id'],dtype='u1'))
        sem.append(np.full(len(f),info['part_number'],dtype='u1'))
    return tuple(map(np.concatenate,(vv,ff,sem,ids)))
