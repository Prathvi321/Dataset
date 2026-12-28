"""Nominal TC60 CAD sweep in mm. Compare link lengths independently of joint angles."""
from verify_step import read,bb,M,Q,rows,output
from kinematics import *
from itertools import combinations
import numpy as np,csv,json
def sample():
 out=[]
 for ang in np.linspace(0,limit,1501):
  t=radians(ang);B,C,u,v,F=state(t)
  moved=lambda p,w:(p[0]+w[0],p[1]+w[1])
  dist=lambda p,q:hypot(p[0]-q[0],p[1]-q[1])
  alt=moved(B,rotate((C0[0]-B0[0],C0[1]-B0[1]),v))
  err=max(dist(alt,C),abs(dist(B,C)-26),abs(dist(C,D0)-30),abs(dist(A,B)-24))
  assert err<1e-10
  out.append([ang,*B,*C,degrees(u),degrees(v),*F,err])
 path=Q/'linkage_sweep.csv'
 if not path.exists():
  with path.open('w',newline='') as f:
   wr=csv.writer(f);wr.writerow('handle_deg,Bx_mm,Bz_mm,Cx_mm,Cz_mm,arm_deg,link_rotation_deg,pad_x_mm,pad_z_mm,closure_error_mm'.split(','));wr.writerows(out)
 else:assert np.allclose(np.loadtxt(path,delimiter=',',skiprows=1),out)
 i=int(np.argmin(np.array(out)[:,8]));assert i==80
 return dict(samples=len(out),increment_deg=.05,peak_closure_mm=max(o[-1] for o in out),lowest_pad_centre_deg=out[i][0],lowest_height_mm=out[i][8],open_pad_height_mm=out[-1][8],open_arm_deg=out[-1][5])
def adjust(s,g,angle):
 if g=='fixed':return s
 (x,z),phi=pose(g,angle);ox,oz=pivots[g]
 return s.rotate((ox,0,oz),(ox,-1,oz),degrees(phi)).translate((x-ox,0,z-oz))
def check():
 kin=sample();bodies=read(M/'assembly_full.step');out=[];peak=0.
 for deg in sorted(set([0,1,2,3,4,5,6,8,10,15,20,25,30,35,40,45,50,55,60,65,70,72,74,75])):
  S=[adjust(s,row['motion_group'],deg) for s,row in zip(bodies,rows)]
  boxes=[bb(s) for s in S];tested=n=0;bad=[]
  for i,j in combinations(range(30),2):
   if rows[i]['motion_group']==rows[j]['motion_group']:continue
   n+=1;q,h=boxes[i],boxes[j]
   if (np.minimum(q[1],h[1])-np.maximum(q[0],h[0])).min()<1e-6:continue
   tested+=1;vol=abs(S[i].intersect(S[j]).Volume());peak=max(peak,vol)
   if vol>1e-5:bad.append([rows[i]['instance_id'],rows[j]['instance_id'],vol])
  gap=S[7].distance(S[-1]);assert abs(gap)<1e-7 if not deg else gap>0
  row=dict(handle_arm_gap_mm=S[7].distance(S[9]),handle_deg=deg,pairs_screened=n,boolean_pairs=tested,stop_gap_mm=gap,interferences=bad)
  print(row,flush=True);out.append(row)
  assert not bad
 output('motion.json',dict(linkage=kin,scope='Full STEP, cross-group pairs at discrete poses. Rigid pairs covered by reference check.',threshold_mm3=1e-5,maximum_common_volume_mm3=peak,poses=out))
if __name__=='__main__':check()
