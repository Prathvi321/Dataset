"""Analytical design examples. Link centrelines only. The 52 cases are not CAD variants."""
from pathlib import Path
from math import *
import csv
def pose(a,t):
 b=50-a;alpha=atan2(30,40)+radians(t-4)
 x=-40+a*cos(alpha);z=a*sin(alpha)
 d=hypot(x,z);q=atan2(z,x)-acos((900+d*d-b*b)/(60*d))-pi/2
 assert abs(hypot(-30*sin(q)-x,30*cos(q)-z)-b)<1e-10
 return q
def rows():
 for j in range(13):
  a=18+.5*j
  split='test' if j>=11 else 'validation' if j in [3,8] else 'train'
  q0=pose(a,0)
  for reach in (45,50,55,60):
   for i in range(151):
    t=i*.5;u=pose(a,t)-q0
    x=reach*cos(u)+26*sin(u);z=40+reach*sin(u)-26*cos(u)
    yield dict(design=f'K{j:02d}-R{reach}',split=split,AB_mm=a,BC_mm=50-a,AD_mm=40,DC_mm=30,reach_mm=reach,handle_deg=t,arm_rad=u,pad_x_mm=x,pad_z_mm=z)
p=Path(__file__).resolve().parents[1]/'training'/'linkage_variants.csv'
data=list(rows());assert len(data)==7852
if p.exists():
 old=list(csv.DictReader(p.open()));assert len(old)==len(data)
 for row,saved in zip(data,old):
  for k,v in row.items():assert saved[k]==v if type(v)==str else abs(float(saved[k])-v)<1e-9
else:
 with p.open('w',newline='') as f:
  writer=csv.DictWriter(f,fieldnames=list(data[0]));writer.writeheader();writer.writerows(data)
