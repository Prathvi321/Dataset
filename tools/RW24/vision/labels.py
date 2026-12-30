"""Run with the compiled mask.so as argument. Existing PNGs are checked and never replaced."""
from pathlib import Path
import sys,ctypes as c,struct,zlib,json,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from load_training import D,M,load,boxes
from PIL import Image
def savepng(path,arr,bits):
 # Encoder for raw orthographic depth and instance labels, unfiltered grayscale.
 def chunk(ty,p):return struct.pack('>I',len(p))+ty+p+struct.pack('>I',zlib.crc32(ty+p))
 h,w=arr.shape
 rows=b''.join(b'\0'+row.tobytes() for row in arr.astype('>u2' if bits==16 else 'u1'))
 if path.exists():
  assert np.array_equal(np.array(Image.open(path)),arr);return
 path.write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,bits,0,0,0,0))+chunk(b'IDAT',zlib.compress(rows,9))+chunk(b'IEND',b''))
 assert np.array_equal(np.array(Image.open(path)),arr)
draw=c.CDLL(sys.argv[1]).draw
draw.argtypes=[c.c_void_p,c.c_void_p,c.c_int,c.c_int,c.c_int,c.c_int,c.c_void_p,c.c_void_p];draw.restype=None
for group in ['depth','masks']:(M/group).mkdir(exist_ok=True)
report={}
for cam in json.loads((M/'cameras.json').read_text())['views']:
 name=cam['image'];w,h=cam['width_px'],cam['height_px']
 mask=np.zeros((h,w),np.uint8);depth=np.full((h,w),np.inf)
 p,f,_,ids=load(camera=name)
 p[:,:2]=p[:,:2]*w/cam['frame_width_mm']+[w/2,h/2]
 p=np.ascontiguousarray(p,'d')
 for k in np.unique(ids):
  a=np.ascontiguousarray(f[ids==k],'i')
  draw(p.ctypes.data,a.ctypes.data,len(a),int(k),w,h,mask.ctypes.data,depth.ctypes.data)
 alpha=np.asarray(Image.open(M/'renders'/name))[:,:,3]>127
 iou=np.sum(alpha&(mask>0))/np.sum(alpha|(mask>0))
 depth[mask==0]=0;assert depth.min()>=0 and depth.max()<6553
 savepng(M/'masks'/name,mask,8)
 savepng(M/'depth'/name,np.rint(depth*10).astype('uint16'),16)
 count=len(boxes(name));print(name,iou,count,flush=True)
 assert iou>.99
 if name=='exploded_view.png':assert count==23
 report[name]=dict(silhouette_iou=float(iou),visible_instances=count)
out=D/'validation'/'vision.json'
if not out.exists():out.write_text(json.dumps(report,indent=2)+'\n')
