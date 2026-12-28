from config import *
import sys,ctypes as c,struct,zlib
sys.path.insert(0,str(D/'tools'))
from verify_geometry import read as readmesh
from PIL import Image
from scipy.spatial.transform import Rotation
def savepng(path,arr,bits):
 # Encoder for raw orthographic depth and instance labels, unfiltered grayscale.
 def chunk(ty,p):return struct.pack('>I',len(p))+ty+p+struct.pack('>I',zlib.crc32(ty+p))
 h,w=arr.shape
 rows=b''.join(b'\0'+row.tobytes() for row in arr.astype('>u2' if bits==16 else 'u1'))
 path.write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,bits,0,0,0,0))+chunk(b'IDAT',zlib.compress(rows,9))+chunk(b'IEND',b''))
 assert np.array_equal(np.array(Image.open(path)),arr)
draw=c.CDLL(str(W/'mask.so')).draw
draw.argtypes=[c.c_void_p,c.c_void_p,c.c_int,c.c_int,c.c_int,c.c_int,c.c_void_p,c.c_void_p];draw.restype=None
cams=json.load(open(W/'cam_full.json'))+json.load(open(W/'cam_exp.json'))+json.load(open(W/'cam_phase.json'))
(M/'depth').mkdir(exist_ok=True);(M/'masks').mkdir(exist_ok=True)
for cam in cams:
 stem=cam['image'][:-4]
 glb=cam['source']
 doc,geo=readmesh(M/glb)
 w,h=cam['width_px'],cam['height_px']
 mask=np.zeros((h,w),np.uint8);depth=np.full((h,w),np.inf,dtype=float)
 mat=np.array([cam['camera_right'],-np.array(cam['camera_up']),-np.array(cam['towards_camera'])])
 for nd in doc['nodes'][1:]:
  v,f=geo[nd['extras']['part_ref']]
  f=np.ascontiguousarray(f,'i')
  points=v.astype('d')@Rotation.from_quat(nd['rotation']).as_matrix().T+nd['translation']
  p=np.ascontiguousarray((points-cam['camera_position_mm'])@mat.T)
  p[:,:2]=p[:,:2]*w/cam['frame_width_mm']+[w/2,h/2]
  draw(p.ctypes.data,f.ctypes.data,len(f),nd['extras']['mask_id'],w,h,mask.ctypes.data,depth.ctypes.data)
 alpha=np.asarray(Image.open(M/'renders'/cam['image']))[:,:,3]>127
 iou=np.sum(alpha&(mask>0))/np.sum(alpha|(mask>0))
 assert iou>.98, iou
 depth[mask==0]=0
 assert depth.min()>=0 and depth.max()<6553
 savepng(M/'masks'/cam['image'],mask,8)
 savepng(M/'depth'/cam['image'],np.rint(depth*10).astype('uint16'),16)
 counts=np.bincount(mask.ravel(),minlength=29)
 print(stem,iou,counts,flush=True)
 if stem=='exploded_view':assert np.min(counts)>30
 cam.update(cylinder_geometry=('section_display' if glb.startswith('section_') else 'complete'),source=glb,instance_mask='masks/'+cam['image'],depth='depth/'+cam['image'],image='renders/'+cam['image'],silhouette_iou=float(iou),visible_pixels={a['instance_id']:int(counts[a['mask_id']]) for a in entries()})
dump(M/'cameras.json',dict(views=cams,depth_mm_per_unit=.1,mask_background=0,depth_background=0,pixel_origin='upper left, pixel centres at half-integers'))
