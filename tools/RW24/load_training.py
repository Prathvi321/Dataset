"""Derive poses, labelled triangles, optional points and boxes without storing phase copies."""
from functools import lru_cache
from verify_geometry import D,M,read
from kinematics import transform
from scipy.spatial.transform import Rotation
import numpy as np,json
rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
@lru_cache(None)
def data():return read(M/'RW24-Motion.glb')[1]
def poses(seconds=0.,camera=None,exploded=False):
 view=None if camera is None else next(r for r in json.loads((M/'cameras.json').read_text())['views'] if r['image']==camera)
 if view:
  if seconds or exploded:raise ValueError('Camera determines angle and layout')
  seconds=view['time_s'] or 0.;exploded=view['layout']=='exploded'
  axes=np.array([view['camera_right'],-np.array(view['camera_up']),-np.array(view['towards_camera'])])
 for r in rows:
  k=r['mask_id']
  t,q,scale=transform(r['translation_mm'],r['motion_group'],seconds)
  if exploded:
   if seconds:raise ValueError('Exploded layout is static')
   t=r['exploded_translation_mm']
  R=Rotation.from_quat(q).as_matrix()
  if view is not None:
   R=axes@R;t=axes@(np.asarray(t)-view['camera_position_mm'])
  yield k,r['part_ref'],R,np.asarray(t),np.asarray(scale)
def load(time_s=0.,camera=None,exploded=False):
 """Concatenated vertices in mm, indexed faces, per-face part number and per-face instance ID."""
 V=[];F=[];labels=[];ids=[];offset=0
 hidden=[] if not camera else next(a for a in json.loads((M/'cameras.json').read_text())['views'] if a['image']==camera)['hidden_mask_ids']
 for k,n,R,t,scale in poses(time_s,camera,exploded):
  if k in hidden:continue
  v,f=data()[n];V.append((v*scale)@R.T+t);F.append(f.astype('i4')+offset);offset+=len(v)
  labels.append(np.full(len(f),int(n[1:3]),'u1'));ids.append(np.full(len(f),k,'u1'))
 return tuple(map(np.concatenate,(V,F,labels,ids)))
def points(seconds=0.,n=2048,seed=48):
 """Balanced by instance, area-weighted within it. Same seed pairs points across angles."""
 v,f,cls,ins=load(seconds);tri=v[f];cp=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
 norm=np.linalg.norm(cp,axis=1);rng=np.random.default_rng(seed);ix=[]
 for k in range(1,24):
  pool=np.flatnonzero(ins==k);areas=norm[pool]
  if k==9:
   v0,f0=data()[rows[k-1]["part_ref"]];tri0=v0.astype(float)[f0];areas=np.linalg.norm(np.cross(tri0[:,1]-tri0[:,0],tri0[:,2]-tri0[:,0]),axis=1)
  ix.extend(rng.choice(pool,size=n,p=areas/areas.sum()))
 ix=np.array(ix);w=rng.dirichlet([1.,1.,1.],len(ix))
 return dict(xyz_mm=np.einsum('ij,ijk->ik',w,tri[ix]),normals=cp[ix]/norm[ix,None],part_number=cls[ix],mask_id=ins[ix],face_index=ix,barycentric=w)
def boxes(image):
 """Visible xywh boxes, mask IDs and pixel areas. A missing ID is hidden or out of frame."""
 from PIL import Image
 mask=np.asarray(Image.open(M/'masks'/image));out=[]
 for mid in np.unique(mask):
  if mid==0:continue
  y,x=np.where(mask==mid)
  out.append(dict(mask_id=int(mid),xywh=[int(z) for z in (x.min(),y.min(),x.max()-x.min()+1,y.max()-y.min()+1)],pixels=len(x)))
 return out
if __name__=='__main__':
 a,b=points(0),points(1.28);assert np.array_equal(a['face_index'],b['face_index'])
 print(len(a['mask_id']),'corresponding points,',len(boxes('exploded_view.png')),'pieces')
