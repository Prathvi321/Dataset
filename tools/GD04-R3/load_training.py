"""Derive poses, labelled triangles, optional points and boxes without storing phase copies."""
from functools import lru_cache
from verify_geometry import D,M,read
from kinematics import transform,wheel_angle_rad
from scipy.spatial.transform import Rotation
import numpy as np,json
rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
@lru_cache(None)
def data():return read(M/'GD04-Motion.glb')[1]
def poses(deg=0.,camera=None,exploded=False):
 view=None if camera is None else next(r for r in json.loads((M/'cameras.json').read_text())['views'] if r['image']==camera)
 if view:
  if deg or exploded:raise ValueError('Camera determines angle and layout')
  deg=view['driver_deg'] or 0.;exploded=view['layout']=='exploded'
  axes=np.array([view['camera_right'],-np.array(view['camera_up']),-np.array(view['towards_camera'])])
 for r in rows:
  k=r['mask_id']
  t,q=transform(r['translation_mm'],r['motion_group'],deg)
  if exploded:
   if deg:raise ValueError('Exploded layout is static')
   t=r['exploded_translation_mm']
  R=Rotation.from_quat(q).as_matrix()
  if view is not None:
   R=axes@R;t=axes@(np.asarray(t)-view['camera_position_mm'])
  yield k,r['part_ref'],R,np.asarray(t)
def load(driver_angle_deg=0.,camera=None,exploded=False):
 """Concatenated vertices in mm, indexed faces, per-face part number and per-face instance ID."""
 V=[];F=[];labels=[];ids=[];offset=0
 for k,n,R,t in poses(driver_angle_deg,camera,exploded):
  v,f=data()[n];V.append(v@R.T+t);F.append(f.astype('i4')+offset);offset+=len(v)
  labels.append(np.full(len(f),int(n[1:3]),'u1'));ids.append(np.full(len(f),k,'u1'))
 return tuple(map(np.concatenate,(V,F,labels,ids)))
def points(deg=0.,n=2048,seed=48):
 """Balanced by instance, area-weighted within it. Same seed pairs points across angles."""
 v,f,cls,ins=load(deg);tri=v[f];cp=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
 norm=np.linalg.norm(cp,axis=1);rng=np.random.default_rng(seed);ix=[]
 for k in range(1,22):
  pool=np.flatnonzero(ins==k);areas=norm[pool]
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
 a,b=points(0),points(90);assert np.array_equal(a['face_index'],b['face_index'])
 print(len(a['mask_id']),'corresponding points,',len(boxes('exploded_view.png')),'pieces')
