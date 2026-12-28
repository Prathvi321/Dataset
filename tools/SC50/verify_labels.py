"""Check instance poses, cameras and COCO RLE against the delivered raw images."""
import numpy as np,json
from PIL import Image
from verify_geometry import read,D,M
from kinematics import transform
from scipy.spatial.transform import Rotation
meta=json.loads((M/'machine_metadata.json').read_text())
coco=json.loads((D/'training'/'coco_instances.json').read_text())
views=json.loads((M/'cameras.json').read_text())['views']
poses=[]
for j,(img,r) in enumerate(zip(coco['images'],views),1):
 assert (D/img['file_name'])==(M/r['image']) and img['id']==j
 mask=np.array(Image.open(M/r['instance_mask']))
 depth=np.array(Image.open(M/r['depth']))
 alpha=np.array(Image.open(M/r['image']))[:,:,3]>127
 assert mask.dtype==np.uint8 and depth.dtype==np.uint16
 assert np.array_equal(mask>0,depth>0)
 assert set(np.unique(mask))<=set(range(29))
 iou=np.sum((mask>0)&alpha)/np.sum((mask>0)|alpha)
 assert np.isclose(iou,r['silhouette_iou']) and iou>.995
 doc,meshes=read(M/r['source'])
 A=np.array([r['camera_right'],-np.array(r['camera_up']),-np.array(r['towards_camera'])])
 assert np.allclose(A@A.T,np.eye(3),atol=1e-6) and np.linalg.det(A)>0
 for obj,node in zip(meta['parts'],doc['nodes'][1:]):
  mid=obj['mask_id'];sid=obj['instance_id']
  assert sid==node['name'] and mid==node['extras']['mask_id']
  assert node['extras']['part_number']==obj['part_number']
  if r['driver_deg'] is None:
   t,q=obj['exploded_translation_mm'],obj['rotation_xyzw']
  else:t,q=transform(obj['translation_mm'],obj['motion_group'],r['driver_deg'],obj['rotation_xyzw'])
  assert np.allclose(node['translation'],t,atol=1e-8) and np.allclose(node['rotation'],q,atol=1e-8)
  pos=(A@(np.array(t)-r['camera_position_mm'])).tolist()
  rot=Rotation.from_matrix(A@Rotation.from_quat(q).as_matrix()).as_quat().tolist()
  area=int((mask==mid).sum());assert area==r['visible_pixels'][sid]
  annotations=[a for a in coco['annotations'] if a['image_id']==j and a['mask_id']==mid]
  assert len(annotations)==int(area>0)
  if area:
   a=annotations[0];z=a['segmentation']
   assert a['category_id']==obj['part_number'] and a['area']==area and a['instance_id']==sid
   v=np.repeat(np.arange(len(z['counts']))%2,z['counts'])
   assert np.array_equal(v.reshape(z['size'],order='F'),mask==mid)
   y,x=np.nonzero(mask==mid)
   assert a['bbox']==[x.min(),y.min(),x.max()-x.min()+1,y.max()-y.min()+1]
  poses.append(dict(image_id=j,instance_id=sid,mask_id=mid,part_number=obj['part_number'],visible_pixels=area,display_section=(r['cylinder_geometry']=='section_display' and obj['part_number']==3),
    model_to_world_translation_mm=t,model_to_world_quaternion_xyzw=q,
    model_to_camera_translation_mm=pos,model_to_camera_quaternion_xyzw=rot))
assert len(poses)==448
target=D/'training'/'pose_targets.jsonl'
if target.exists():
 old=list(map(json.loads,target.read_text().splitlines()));assert len(old)==len(poses)
 for p,t in zip(poses,old):
  for k in p:
   if k.endswith('xyzw'):assert np.isclose(abs(np.dot(t[k],p[k])),1)
   elif type(p[k])==list:assert np.allclose(t[k],p[k])
   else:assert t[k]==p[k]
else:target.write_text(''.join(json.dumps(a)+'\n' for a in poses))
print('Checked all %d camera poses and %d COCO annotations.'%(len(poses),len(coco['annotations'])))
