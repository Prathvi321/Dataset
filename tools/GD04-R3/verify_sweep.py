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
 report=dict(geometry='Rigid GLB sections. Tessellated surfaces, unloaded imposed poses.',heights_mm=dict(pin_and_lock=30,disc=16,arm=42.4),input_range_deg=[-180,180],increment_deg=0.25,samples=len(out),minimum_section_gap_mm=dict(zip(labels,low)))
 def check_pairing(driver,offset):
  a=math.radians(driver);b=lt.wheel_angle_rad(driver)+math.radians(offset)
  p,l,w=[geometry(rot(shape,pivot,z)) for shape,pivot,z in [(pin,0.,a),(lock,0.,a),(wheel,[C,0.],b)]]
  areas=[stats(j,w)[1] for j in [p,l]]
  for node in [p,l,w]:dest(node)
  return areas
 def threshold(x,sign):
  # At a fixed crank angle perturb only the output wheel. Scan then bisect.
  lo=0.
  for i in range(1,161):
   hi=i*.025
   if max(check_pairing(x,hi*sign))>1e-9:break
   lo=hi
  else:raise AssertionError((x,sign,'no crossing'))
  for _ in range(16):
   mid=.5*(hi+lo)
   if max(check_pairing(x,mid*sign))>1e-9:hi=mid
   else:lo=mid
  who=['pin','sector'][int(np.argmax(check_pairing(x,sign*hi)))]
  return round(hi*sign,6),who
 def compare(x):
  neg,a=threshold(x,-1);pos,b=threshold(x,1)
  return dict(driver_deg=x,cw_offset_deg=neg,cw_limit=a,ccw_offset_deg=pos,ccw_limit=b)
 offsets=[compare(d) for d in [-50,-46,-45,-40,-20,0,20,40,45,46,50,60,90,135,180]]
 report.update(free_play_method='Hold input, perturb output to first detected section overlap above 1e-9 mm², 0.025 degree scan then 16 bisections. Interference with pin or lock only. Mesh approximation limits accuracy.',angular_limits=offsets)
 a=math.degrees(math.asin(.12/(C-40)))
 assert abs(offsets[5]['ccw_offset_deg']-a)<.005
 assert offsets[-1]['ccw_limit']==offsets[-1]['cw_limit']=='sector'
 report['negative_controls']=[]
 for x in [0,180]:
  pin_area,lock_area=check_pairing(x,2)
  assert (pin_area>0 if x==0 else lock_area>0)
  report['negative_controls'].append(dict(input_deg=x,extra_output_deg=2,pin_overlap_mm2=pin_area,sector_overlap_mm2=lock_area))
 path=M.parents[1]/'validation'/'sweep.json'
 if not path.exists():path.write_text(json.dumps(report,indent=2)+'\n')
 else:
  q=json.loads(path.read_text())
  for n,g in report['minimum_section_gap_mm'].items():assert abs(g-q['minimum_section_gap_mm'][n])<.0001
  for a,b in zip(offsets,q['angular_limits']):
   for k in a:assert a[k]==b[k] or (k.endswith('_deg') and abs(a[k]-b[k])<.0001)
 if len(sys.argv)>1:
  with open(sys.argv[1],'x',newline='') as f:
   wt=csv.writer(f);wt.writerow(['input_deg','output_deg']+[name+'_gap_mm' for name in labels]);wt.writerows(out)
if __name__=='__main__':sweep()
