"""Sample the critical moving GLB sections. Requires NumPy, SciPy and libgeos_c."""
import sys,math,itertools,ctypes as ct,json, csv
from pathlib import Path
import numpy as np
from kinematics import state
from ctypes.util import find_library
import load_training as lt
from verify_geometry import M
lib=ct.CDLL(find_library('geos_c') or 'libgeos_c.so.1')
P=ct.c_void_p;D=ct.c_double;I=ct.c_int
def func(name,t,*args):
 x=getattr(lib,name);x.restype=t;x.argtypes=args;return x
func('initGEOS',None,P,P)(None,None)
wkt=func('GEOSGeomFromWKT',P,ct.c_char_p)
dest=func('GEOSGeom_destroy',None,P)
xor=func('GEOSSymDifference',P,P,P)
inter=func('GEOSIntersection',P,P,P)
area=func('GEOSArea',I,P,ct.POINTER(D))
dist=func('GEOSDistance',I,P,P,ct.POINTER(D))
valid=func('GEOSisValid',ct.c_byte,P)
def rings(V,F,z):
 edge={}
 for abc in F:
  f=[(int(i),int(k)) if i<k else (int(k),int(i)) for i,k in zip(abc,np.roll(abc,-1)) if (V[i,2]-z)*(V[k,2]-z)<0]
  if f:
   a,b=f
   edge.setdefault(a,[]).append(b)
   edge.setdefault(b,[]).append(a)
 out=[]
 while edge:
  first=pt=next(iter(edge))
  poly=[]
  while True:
   row=edge.pop(pt);assert len(row)==2
   a,b=V[list(pt)]
   poly.append((a+(b-a)*(z-a[2])/(b[2]-a[2]))[:2])
   pt=next((k for k in row if k in edge),None)
   if pt is None:
    assert first in row
    break
  out.append(np.array(poly+[poly[0]]))
 return out
wkb=func('GEOSGeomFromWKB_buf',P,P,ct.c_size_t)
import struct
def geometry(rings):
 acc=None
 for ring in rings:
  s=struct.pack('<BIII',1,3,1,len(ring))+ring.astype('<f8').tobytes()
  p=wkb(s,len(s));assert p and valid(p)
  if acc:
   h=xor(acc,p);dest(acc);dest(p);acc=h
  else:acc=p
 assert acc and valid(acc)
 return acc
def ar(p):
 d=D();assert area(p,ct.byref(d));return d.value
def stats(a,b):
 d=D();assert dist(a,b,ct.byref(d))
 if d.value>0:return (d.value,0.)
 o=inter(a,b);assert o
 v=ar(o);dest(o)
 return (0.,v)
def test():
 v,f,_,ids=lt.load()
 wheel=rings(v,f[ids==7],1.37);pawl=rings(v,f[ids==8],1.37)
 def clearance(deg,s):
  a=math.radians(deg);c=math.cos(a);sn=math.sin(a)
  A=geometry([r@np.array([[c,sn],[-sn,c]]) for r in wheel])
  B=geometry([r+[s,0] for r in pawl]);g,o=stats(A,B);dest(A);dest(B)
  return g,o
 # Extract actual keyframes from the delivered file. Evaluate short-arc rotation interpolation.
 d=(M/'RW24-Motion.glb').read_bytes();n=struct.unpack_from('<I',d,12)[0]
 doc=json.loads(d[20:20+n])
 def readacc(index):
  r=doc['accessors'][index];b=doc['bufferViews'][r['bufferView']]
  return np.frombuffer(d,dtype='<f4',count=b['byteLength']//4,offset=28+n+b['byteOffset']).reshape(r['count'],-1).astype(float)
 clip=doc['animations'][0]
 data={}
 for ch in clip['channels']:
  sm=clip['samplers'][ch['sampler']];k=ch['target'];assert sm['interpolation']=='LINEAR'
  ts=readacc(sm['input']).ravel()
  data[k['node'],k['path']]=readacc(sm['output'])
 assert len(ts)==1921 and np.allclose(ts,np.arange(len(ts))/240)
 def angles(node):
  arr=data[node,'rotation'];return np.degrees(2*np.unwrap(np.arctan2(arr[:,2],arr[:,3])))
 h=angles(24);o=angles(25)
 s=data[8,'translation'][:,0]-24.9
 assert np.allclose(s+32,data[9,'translation'][:,0]-8.5*data[9,'scale'][:,0],atol=1e-5,rtol=0)
 assert np.allclose(49,data[9,'translation'][:,0]+8.5*data[9,'scale'][:,0],atol=1e-5,rtol=0)
 assert np.max(np.abs(o-np.array([state(i/240)['output_deg'] for i in range(len(ts))])))<1e-5
 maximum=0;gaps={};samples=[]
 for j in range(1921):
  i=j//4;u=j%4/4
  def mix(arr):return arr[i]*(1-u)+arr[i+1]*u
  delta=mix(o)-mix(h);lift=mix(s)
  g,overlap=clearance(delta,lift)
  phase=state(j/960)['phase'];maximum=max(maximum,overlap)
  gaps.setdefault(phase,[]).append(g)
  samples.append((j/960,phase,delta,lift,g,overlap))
 bad=[dict(relative_deg=a,imposed_lift_mm=0,overlap_mm2=clearance(a,0)[1]) for a in [-1,12]]
 print(maximum,bad,flush=True)
 assert maximum<1e-5 and all(b['overlap_mm2']>.1 for b in bad)
 q=dict(samples=len(samples),section_z_mm=1.37,scope='First two seconds. Four intervals per key interval, interpolated GLB pawl and wheel poses in the head frame. Full 2D section at one height. Numerical residuals at coincident faces allowed.',max_overlap_mm2=maximum,limit_mm2=1e-5,
  phase_gap_range_mm={n:[min(vals),max(vals)] for n,vals in gaps.items()},negative_controls=bad)
 destpath=M.parents[1]/'validation'/'sweep.json'
 if not destpath.exists():destpath.write_text(json.dumps(q,indent=2)+'\n')
 if len(sys.argv)>1:
  with open(sys.argv[1],'x',newline='') as stream:
   w=csv.writer(stream);w.writerow(['time_s','phase','relative_deg','lift_mm','gap_mm','overlap_mm2']);w.writerows(samples)
if __name__=='__main__':test()
