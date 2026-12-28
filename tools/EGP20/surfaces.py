"""Sample matching surface points on all 23 parts. Integer labels and CAD mm. Python + NumPy + SciPy."""
import json
import numpy as np
from motion import load, D, M
def sample(n=4096,seed=20261227):
    rng=np.random.default_rng(seed)
    v,f,sem,ins=load()
    e,ff,ss,ii=load(view='exploded')
    assert np.array_equal(f,ff) and np.array_equal(ii,ins) and np.array_equal(ss,sem)
    tris=v[f]
    cp=np.cross(tris[:,1]-tris[:,0],tris[:,2]-tris[:,0])
    norm=np.linalg.norm(cp,axis=1)
    assert norm.min()>0
    ids=[]
    for k in range(1,24):
        pool=np.nonzero(ins==k)[0]
        ids.append(rng.choice(pool,size=n,p=norm[pool]/norm[pool].sum()))
    ix=np.concatenate(ids)
    rng.shuffle(ix)
    bary=rng.dirichlet([1,1,1],len(ix))
    def points(x):return np.einsum('ij,ijk->ik',bary,x[f[ix]]).astype('f4')
    X=points(v)
    E=points(e)
    N=(cp[ix]/norm[ix,None]).astype('f4')
    assert np.allclose(np.linalg.norm(N,axis=1),1)
    for row in json.loads((M/'machine_metadata.json').read_text())['parts']:
        ok=ins[ix]==row['mask_id']
        assert ok.sum()==n and (sem[ix][ok]==row['part_number']).all()
        shift=np.subtract(row['exploded_translation_mm'],row['translation_mm'])
        assert np.max(np.abs((E[ok]-X[ok])-shift))<0.00005
    return dict(xyz_mm=X,xyz_exploded_mm=E,normal=N,part_number=sem[ix],mask_id=ins[ix],
        face_index=ix.astype('i4'),barycentric=bary.astype('f4'))
if __name__=='__main__':
    arr=sample()
    path=D/'training'/'surface_pairs.npz'
    if not path.exists():np.savez_compressed(path,**arr)
    with np.load(path,allow_pickle=False) as refdata:
        for k,v in arr.items():assert np.allclose(v,refdata[k],rtol=1e-6,atol=1e-6)
    print('Checked',len(arr['xyz_mm']),'corresponding sample pairs')
