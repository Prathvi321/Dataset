"""Ideal one-pin external drives. Only N=4 corresponds to the supplied CAD."""
from math import pi, sin, cos, asin, acos, sqrt, degrees, isclose
from pathlib import Path
import csv
def design(n,throw_mm=40):
 if not isinstance(n,int) or n<3 or throw_mm<=0:raise ValueError('Use an integer slot count of 3 or more and a positive throw')
 m=1/sin(pi/n)
 # Positive root of 2m u² + (m²+1)u - 4m = 0. u=cos(x).
 u=8*m/(sqrt((m*m+1)**2+32*m*m)+m*m+1)
 a=acos(u);beta=pi/2-pi/n
 def q(x):return m*(m*m-1)*sin(x)/(m*m+1-2*m*cos(x))**2
 assert 0<a<beta
 assert q(a)>=max(q(i*beta/2000) for i in range(2001))-1e-10
 return dict(slots=n,spacing_mm=m*throw_mm,step_deg=-360/n,index_arc_deg=degrees(2*beta),
  dwell_fraction=.5+1/n,peak_abs_ratio=1/(m-1),accel_peak_phase_abs_deg=degrees(a),
  peak_abs_q_per_rad=q(a),edge_abs_q_per_rad=q(beta))
if __name__=='__main__':
 rows=[design(n) for n in [3,4,5,6,8,10,12]]
 from kinematics import state
 from math import radians
 r=rows[1];assert isclose(state(radians(r['accel_peak_phase_abs_deg']))[2],r['peak_abs_q_per_rad'])
 dest=Path(__file__).resolve().parents[1]/'research'/'slot_comparison.csv'
 if not dest.exists():
  with dest.open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
 else:
  stored=list(csv.DictReader(dest.open()));assert len(stored)==len(rows)
  for a,b in zip(rows,stored):
   for key,v in a.items():assert isclose(float(b[key]),v)
 print(r)
