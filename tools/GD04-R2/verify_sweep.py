"""Sample the critical moving GLB sections. Requires NumPy, SciPy and libgeos_c."""
import sys,math,itertools,ctypes as ct,json, csv
from pathlib import Path
import numpy as np
from kinematics import C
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
def setup(exploded=False):
 v,f,cl,ins=lt.load(exploded=exploded)
 B={}
 for j in range(1,22):
  fj=f[ins==j]
  h=v[np.unique(fj)]
  B[j]=(h.min(0),h.max(0),fj,np.unique(h[:,2]))
 return v,B
def rot(R,xy,theta):
 c,s=math.cos(theta),math.sin(theta);E=np.array([[c,s],[-s,c]])
 return [(r-xy)@E+xy for r in R]
def sweep():
 v,B=setup()
 def s(i,z):return rings(v,B[i][2],z)
 disc=s(6,16);lock=s(6,30);pin=s(7,30);wheel=s(8,30);arm=s(11,42.4)
 bolt=geometry(s(12,16));bolt3=geometry(s(14,16))
 spacer=geometry(s(17,16));washer=geometry(s(19,42.4))
 out=[]
 for x in np.linspace(-180,180,1441):
  a=math.radians(x);b=lt.wheel_angle_rad(x)
  p,l,w,d,h=[geometry(rot(shape,pivot,z)) for shape,pivot,z in [(pin,0.,a),(lock,0.,a),(wheel,[C,0.],b),(disc,0.,a),(arm,0.,a)]]
  vals=[stats(j,k) for j,k in [(p,w),(l,w),(d,bolt),(d,bolt3),(d,spacer),(h,washer)]]
  out.append([float(x),math.degrees(b)]+[g if g>0 else -area for g,area in vals])
  for f in (p,l,w,d,h):dest(f)
 for f in (bolt,bolt3,spacer,washer):dest(f)
 labels=['pin_wheel','lock_wheel','disc_mount01','disc_mount03','disc_spacer','arm_output_cap_washer']
 low=np.min(np.array(out)[:,2:],axis=0)
 print('minima',dict(zip(labels,low)),flush=True)
 assert min(low)>0, 'Contact or collision in a sampled section.'
 path=M.parents[1]/'validation'/'sweep.csv'
 if not path.exists():
  with open(path,'w',newline='') as f:
   wt=csv.writer(f);wt.writerow(['input_deg','output_deg']+[name+'_gap_mm' for name in labels]);wt.writerows(out)
 else:assert np.allclose(out,np.loadtxt(path,delimiter=',',skiprows=1),atol=1e-6)
if __name__=='__main__':sweep()
