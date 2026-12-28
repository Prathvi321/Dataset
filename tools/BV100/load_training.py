"""Return the BV100 labelled triangle soup as indexed arrays in the original CAD frame."""
import json,math,numpy as np
from verify_geometry import read, M
def load(gap_mm=40.,swivel_degrees=0.,exploded=False):
    """Return vertices_mm, faces, per-face part_number, per-face mask_id. Uses right-handed XYZ with Z up."""
    if not (0<=gap_mm<=75 and -45<=swivel_degrees<=45):
        raise ValueError('Expected 0 to 75 mm of opening and -45 to 45 degrees of swivel.')
    if exploded and (gap_mm!=40 or swivel_degrees!=0):
        raise ValueError('The exploded layout has a single pose.')
    doc,meshes=read(M/('assembly_exploded.glb' if exploded else 'assembly_full.glb'))
    vv=[];ff=[];pp=[];ii=[];offset=0
    shift=gap_mm-40.
    a=2*math.pi*shift/4
    spin=np.array([[1,0,0],[0,math.cos(a),-math.sin(a)],[0,math.sin(a),math.cos(a)]])
    b=math.radians(swivel_degrees)
    swivel=np.array([[math.cos(b),-math.sin(b),0],[math.sin(b),math.cos(b),0],[0,0,1]])
    axis=np.array([0.,0.,76.])
    for n in doc['nodes'][1:]:
        info=n['extras'];pid=info['part_number']
        p,f=meshes[info['part_ref']]
        # The supplied instance rotations are either identity or 180 degrees around Z.
        q=p.astype(float)*([-1,-1,1] if n['rotation'][2] else [1,1,1])+n['translation']
        if info['moves_with_jaw']:q[:,0]+=shift
        if pid in (15,16):q=(q-axis)@spin.T+axis
        if pid!=8:q=q@swivel.T
        vv.append(q);ff.append(f.astype(np.int32)+offset);offset+=len(q)
        pp.append(np.full(len(f),pid,dtype=np.uint8))
        ii.append(np.full(len(f),info['mask_id'],dtype=np.uint8))
    return tuple(map(np.concatenate,[vv,ff,pp,ii]))
if __name__=='__main__':
    for gap in (0.,12.5,40.,75.):
        v,f,part,label=load(gap)
        assert len(set(part))==16 and len(set(label))==23
        fl=f[(part==6)]
        xs=[v[f[label==i].ravel(),0] for i in np.unique(label[part==6])]
        assert abs(xs[1].min()-xs[0].max()-gap)<.0001
        print(f'{gap:g} mm, {len(v)} vertices, {len(f)} triangles, 23 instance labels')
