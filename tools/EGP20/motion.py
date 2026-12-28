"""EGP20 educational poses and mid-plane mesh check. Run with Python 3, NumPy and SciPy."""
import numpy as np,math,json,csv
from functools import lru_cache
from scipy.spatial import cKDTree
from verify_geometry import read,D,M
@lru_cache(None)
def cached(view):
    if view not in ['full','open','exploded']:raise ValueError(view)
    return read(M/('assembly_'+view+'.glb'))
def rotate(points,c,a):
    cs=math.cos(a);sn=math.sin(a)
    return (points-c)@np.array([[cs,sn],[-sn,cs]])+c
def load(angle_rad=0.,view='full'):
    """Return vertices in CAD mm, faces, semantic and instance IDs per triangle."""
    if view=='exploded' and angle_rad:raise ValueError('The exploded layout is static.')
    doc,meshes=cached(view);vv=[];ff=[];cl=[];ins=[];off=0
    for n in doc['nodes'][1:]:
        x=n['extras'];p=x['part_number']
        v,f=meshes[x['part_ref']]
        v=v.astype(float)+n['translation']
        if p in (4,5,12):
            v[:,:2]=rotate(v[:,:2],[20 if p==5 else -20,0],-angle_rad if p==5 else angle_rad)
        vv.append(v);ff.append(f.astype(np.int32)+off);off+=len(v)
        cl.append(np.full(len(f),p,np.uint8));ins.append(np.full(len(f),x['mask_id'],np.uint8))
    return tuple(map(np.concatenate,(vv,ff,cl,ins)))
def section(number):
    doc,meshes=cached('full')
    node=next(n for n in doc['nodes'][1:] if n['extras']['part_number']==number)
    verts,F=meshes[node['extras']['part_ref']]
    v=verts.astype(float)+node['translation'];t=v[F]
    t=t[(t[:,:,2].min(1)<0)&(t[:,:,2].max(1)>0)]
    b=t[:,[1,2,0],:]
    crossing=(t[:,:,2]*b[:,:,2])<0
    assert np.all(crossing.sum(1)==2)
    p=t[crossing];q=b[crossing]
    seg=(p+(q-p)*(-p[:,2]/(q[:,2]-p[:,2]))[:,None])[:,:2].reshape(-1,2,2)
    pieces=np.ceil(np.linalg.norm(seg[:,1]-seg[:,0],axis=1)/.10).astype(int)
    ids=np.repeat(np.arange(len(seg)),pieces)
    k=(np.arange(len(ids))-np.repeat(np.cumsum(pieces)-pieces,pieces))/pieces[ids]
    direction=seg[ids,1]-seg[ids,0];l=seg[ids,0]+direction*k[:,None]
    return np.stack([l,l+direction/pieces[ids,None]],axis=1)
def cross(a,b):return a[:,0]*b[:,1]-a[:,1]*b[:,0]
def dist(p,a,b):
    t=((p-a)*(b-a)).sum(1)/((b-a)**2).sum(1)
    return np.linalg.norm(p-a-np.clip(t,0,1)[:,None]*(b-a),axis=1)
def clearance(A,B):
    A=A[A[:,:,0].max(1)>-2.4];B=B[B[:,:,0].min(1)<2.4]
    hits=cKDTree(A.mean(1)).sparse_distance_matrix(cKDTree(B.mean(1)),.25,output_type='coo_matrix')
    a,b=A[hits.row].transpose(1,0,2);p,q=B[hits.col].transpose(1,0,2)
    inside=(cross(b-a,p-a)*cross(b-a,q-a)<0)&(cross(q-p,a-p)*cross(q-p,b-p)<0)
    if inside.any():return 0.
    ans=min(dist(a,p,q).min(),dist(b,p,q).min(),dist(p,a,b).min(),dist(q,a,b).min())
    assert ans<.15
    return float(ans)
if __name__=='__main__':
    A,B=section(4),section(5)
    out=[]
    for j in range(721):
        a=math.pi*j/360
        gap=clearance(rotate(A,[-20,0],a),rotate(B,[20,0],-a))
        out.append((round(a,10),round(-a,10),round(gap,8)))
    print('minimum planar separation (mm)',min(t[2] for t in out),'maximum',max(t[2] for t in out))
    assert min(t[2] for t in out)>.02
    path=D/'validation'/'gear_sweep.csv'
    if not path.exists():
        with path.open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['drive_rad','idler_delta_rad','min_profile_separation_mm']);w.writerows(out)
