"""Usage: python tools/render.py OUT CACHE [tool_id ...]. Compile raster.cpp as documented."""
import os, json,sys,ctypes,math,multiprocessing as mp
from pathlib import Path as P
import numpy as np
from PIL import Image,ImageFilter
from cad import palette
from build_cad import save
lib=ctypes.CDLL(str(P(sys.argv[2]).resolve()/'raster.so'))
out,cache=map(P,sys.argv[1:3])
def ptr(a):return ctypes.c_void_p(a.ctypes.data)
def unit(a):return np.array(a)/np.linalg.norm(a)
def project(target,name,objs,direction,up,scale_w=1.17,crop=None,w=1024,h=768,single=False):
 z=unit(direction);x=unit(np.cross(up,z));y=np.cross(z,x);R=np.array([x,y,z]).T
 cloud=np.vstack([a[0] for a in objs])@R
 lo,hi=cloud.min(axis=0),cloud.max(axis=0)
 cen=(hi+lo)/2
 span=max(hi[0]-lo[0],(hi[1]-lo[1])*w/h)*scale_w
 if crop:
  cen=np.array(crop[:3])@R;span=crop[3]
 center=R@cen
 camz=hi[2]+span*1.6
 hw=2*w;hh=h*2;K=hw/span
 Z=np.full((hh,hw),-1e10,'f');ID=np.zeros((hh,hw),'u1');N=np.zeros((hh,hw,3),'f')
 cols=np.zeros((255,5),'f')
 for v,n,f,mat,idx in objs:
  p=(v@R-cen)*K
  p[:,0]+=w;p[:,1]=h-p[:,1]
  b=np.ascontiguousarray(np.hstack([p,n@R]),'f')
  color,mt,den=palette[mat];cols[idx]=[*bytes.fromhex(color),float(den>2550),float(mt=='wood')]
  lib.raster(hw,hh,ptr(b),ptr(f),len(f),idx,ptr(Z),ptr(ID),ptr(N))
 color=np.zeros((hh,hw,3),'u1')
 lib.light(hw,hh,ptr(Z),ptr(ID),ptr(N),ptr(cols),ptr(color))
 # Flat clean background and a restrained screen-space drop shadow.
 im=Image.fromarray(color)
 alpha=Image.fromarray((ID>0).astype('u1')*255)
 im.putalpha(alpha)
 im=im.resize((w,h),Image.Resampling.LANCZOS)
 bg=Image.new('RGB',(w,h),(246,248,250))
 mask=im.getchannel('A').filter(ImageFilter.GaussianBlur(w/95)).point(lambda a:round(a*.17))
 bg.paste((36,52,67),(w//190,w//115,w+w//190,h+w//115),mask)
 bg.paste(im,(0,0),im)
 rgbfile=target/'iso.png' if single else target/'renders'/(name+'.png')
 bg.save(rgbfile,compress_level=3)
 info=dict(image=rgbfile.name,width_px=w,height_px=h,projection='orthographic',frame_width_mm=span,camera_position_mm=center+z*(camz-cen[2]),target_mm=center,camera_right=x,camera_up=y,towards_camera=z)
 if single:return info
 # The nearest occupied subpixel provides both integer labels at silhouettes.
 zz=Z.reshape(h,2,w,2).transpose(0,2,1,3).reshape(h,w,4)
 ids=ID.reshape(h,2,w,2).transpose(0,2,1,3).reshape(h,w,4)
 best=np.argmax(zz,axis=2)[:,:,None]
 idm=np.take_along_axis(ids,best,2)[:,:,0]
 depth=(camz-cen[2])-np.take_along_axis(zz,best,2)[:,:,0].astype('d')/K
 step=(camz-lo[2]+span*.01)/65534
 depth=np.clip(np.rint(depth/step),1,65535).astype(np.uint16)
 depth[idm==0]=0
 Image.fromarray(idm).save(target/'masks'/(name+'.png'))
 Image.fromarray(depth).save(target/'depth'/(name+'.png'))
 info.update(mm_per_depth_unit=step,visible=[])
 for idx in np.unique(idm):
  if idx==0:continue
  v,u=np.where(idm==idx)
  info['visible'].append(dict(mask_id=int(idx),pixels=len(u),bbox_xywh_px=[int(u.min()),int(v.min()),int(u.max()-u.min()+1),int(v.max()-v.min()+1)]))
 assert info['visible'],(name,target)
 return info
def make(k):
 meta=json.loads((cache/(k+'.json')).read_text())
 target=out/'machines'/meta['machine_id']
 for sub in ['renders','masks','depth']:(target/sub).mkdir(exist_ok=True)
 objs=[];sep=[];angles=[];paths=[]
 with np.load(cache/(k+'.npz')) as data:
  for i,item in enumerate(meta['parts']):
   v,n,f=[data[a+str(i)] for a in 'pnf'];f=f.astype('i4')
   off=np.array(item['translation_mm'])
   tail=(n,f,item['finish'],i+1)
   objs.append((v,*tail));sep.append((v-off+item['exploded_translation_mm'],*tail))
   path=out/'parts_library'/item['part_ref']
   part={a:item[a] for a in ('name','part_ref','role','material_id','finish','extents_mm','centroid_local_mm','volume_mm3','surface_area_mm2','mass_kg')}
   part['camera']=project(path,'iso',[(v-off,*tail)],(.57,-.91,1.55),(-.47,1,.12),w=640,h=640,single=True)
   save(path/'part_base.json',part)
 cam=[]
 cam.append(project(target,'assembly',objs,(-.69,-1.03,1.89),(-.92,1,.19)))
 cam.append(project(target,'top',objs,(0,0,1),(0,1,0),w=1024,h=576))
 cam.append(project(target,'reverse',objs,(1.27,-.83,-1.5),(.52,1,0)))
 if len(objs)>1:cam.append(project(target,'exploded_view',sep,(-.54,-1.45,1.24),(-.61,1,.17),w=1024,h=880))
 if meta['detail']:cam.append(project(target,'detail',objs,(-1.15,-.34,1.14) if 'pitch_mm' in meta['dims'] else (1,-.66,1.68),(-.23,1,0),crop=meta['detail'],w=768,h=768))
 if meta['motion']:
  posed=[]
  for obj,item in zip(objs,meta['parts']):
   v,n,*rest=obj
   if item['motion_group'] in meta['motion']:
    d=meta['motion'][item['motion_group']]
    theta=math.radians(d['angle_deg']);a,b,c=d['axis'];M=np.array([[0,-c,b],[c,0,-a],[-b,a,0]])
    Q=np.eye(3)+math.sin(theta)*M+(1-math.cos(theta))*M@M
    v=(v-d['pivot_mm'])@Q.T+d['pivot_mm']+d['translation_mm'];n=n@Q.T
   posed.append((v,n,*rest))
  cam.append(project(target,'working',posed,(.46,-1.6,1),(-.35,1,0)))
 save(target/'cameras.json',dict(views=cam))
 print(k,len(cam),flush=True)
if __name__=='__main__':
 with mp.get_context('fork').Pool(int(os.getenv('JOBS',4))) as pool:
  pool.map(make,sys.argv[3:] or [f.stem for f in cache.glob('*.npz')],chunksize=1)
