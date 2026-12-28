"""Bracket selected wheel interference thresholds with independent STEP intersections."""
from pathlib import Path
from verify_step import Q,D,rows,read
from kinematics import C,state
import json,math
def solid(k):
 r=rows[k-1];assert r['mask_id']==k
 return read(D/'parts_library'/r['part_ref']/'model.step')[0].translate(tuple(r['translation_mm']))
def rot(s,c,a):
 return s.rotate((c,0,0),(c,0,1),a)
def check():
 samples=json.loads((Q/'sweep.json').read_text())['angular_limits']
 disk=solid(6);pin=solid(7);wheel=solid(8);pairs=[]
 for e in samples:
  a=e['driver_deg']
  if a not in [0,45,50,90,180]:continue
  t=math.degrees(state(math.radians(a))[0])
  for edge in ['cw','ccw']:
   off=e[edge+'_offset_deg'];other=rot(pin if e[edge+'_limit']=='pin' else disk,0,a)
   def overlap(shift):
    w=rot(wheel,C,t+off+math.copysign(1,off)*shift)
    return abs(other.intersect(w).Volume())
   lo,hi=overlap(-.015),overlap(.015)
   print(a,edge,off,lo,hi,flush=True)
   assert lo<1e-7 and hi>1e-7
   pairs.append(dict(driver_deg=a,direction=edge,below_mm3=lo,above_mm3=hi))
 rep=dict(test='For each listed direction, compare the limiting solid in sweep.json to the STEP wheel at the mesh threshold magnitude minus and plus 0.015 degrees. Volume threshold 1e-7 mm³. Other interfaces excluded.',results=pairs)
 path=Q/'step_limits.json'
 if not path.exists():path.write_text(json.dumps(rep,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':check()
