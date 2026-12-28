"""Two independent checks. Sweep the exact linkage and repeat CAD interference at equally spaced poses."""
from verify_step import read,bb,M,Q,rows,output
from kinematics import state,r,l
from math import sin,cos,pi,radians,degrees,hypot,sqrt
from itertools import combinations
import numpy as np,csv,json
def sample():
 out=[];D=0.
 for a in np.linspace(0,2*pi,1441):
  x,z,u,v,w,b,db,ddb=state(a)
  closure=hypot(x+l*sin(b),z+l*cos(b)-u)
  assert closure<1e-12
  D=max(D,closure)
  out.append([a,x,z,u,r+l-u,b,v,w,closure])
  assert u+0.022<.128 and u-.016>.04
 arr=np.array(out)
 assert np.isclose(np.ptp(arr[:,3]),.04)
 path=Q/'linkage_sweep.csv'
 if not path.exists():
  with path.open('w',newline='') as f:
   wr=csv.writer(f);wr.writerow('crank_rad,pin_x_m,pin_z_m,wrist_z_m,travel_down_m,tilt_rad,dz_da_m_per_rad,d2z_da2_m_per_rad2,closure_error_m'.split(','));wr.writerows(out)
 else:assert np.allclose(np.loadtxt(path,delimiter=',',skiprows=1),arr)
 return dict(samples=len(arr),increment_deg=.25,peak_closure_m=D,stroke_m=np.ptp(arr[:,3]),max_abs_rod_tilt_rad=max(abs(arr[:,5])),minimum_lower_skirt_margin_m=min(arr[:,3])-.016-.040,minimum_open_top_margin_m=.128-.022-max(arr[:,3]))
def pose(s,g,angle):
 a=radians(angle);x,z,u,v,w,b,db,ddb=state(a)
 if g=='crank':return s.rotate((0,0,0),(0,1,0),angle)
 if g=='slider':return s.translate((0,0,1000*(u-r-l)))
 if g=='rod':return s.rotate((0,0,20),(0,1,20),degrees(b)).translate((1000*x,0,1000*z-20))
 return s
def check():
 kin=sample();A=read(M/'assembly_full.step')
 out=[];maxv=0.
 for angle in range(0,360,15):
  S=[pose(s,row['motion_group'],angle) for s,row in zip(A,rows)]
  boxes=[bb(s) for s in S]
  t=0;n=0;bad=[]
  for i,j in combinations(range(28),2):
   if rows[i]['motion_group']==rows[j]['motion_group']:continue
   n+=1;a,b=boxes[i],boxes[j]
   if (np.minimum(a[1],b[1])-np.maximum(a[0],b[0])).min()<1e-6:continue
   t+=1;vol=abs(S[i].intersect(S[j]).Volume())
   maxv=max(maxv,vol)
   if vol>1e-5:bad.append([rows[i]['instance_id'],rows[j]['instance_id'],vol])
  row=dict(angle_deg=angle,pairs_screened=n,boolean_pairs=t,interferences=bad)
  print(row,flush=True);out.append(row)
  assert not bad
 output('motion.json',dict(linkage=kin,scope='Full STEP. Pairs in different motion groups at 15 degree intervals. Internal group pairs are rigid and covered by the reference test.',threshold_mm3=1e-5,maximum_common_volume_mm3=maxv,poses=out))
if __name__=='__main__':check()
