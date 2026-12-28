"""Analytical links only. Ratios split for a regression exercise, without new CAD variants."""
from math import sqrt,sin,cos,asin,pi,hypot
from pathlib import Path
import csv
dest=Path(__file__).resolve().parents[1]/'training'/'linkage_variants.csv'
def rows():
 for j in range(13):
  ratio=2.5+.25*j
  split='test' if ratio>=5.25 else 'validation' if j in (3,9) else 'train'
  for R in (.012,.02,.032,.05):
   L=R*ratio
   for deg in range(0,360,2):
    a=deg*pi/180;x=R*sin(a);z=R*cos(a);h=sqrt(L*L-x*x);u=z+h
    b=-asin(x/L);v=-x-x*z/h;w=-z-(z*z-x*x)/h-(x*z)**2/h**3
    assert abs(hypot(x,u-z)-L)<1e-12
    yield dict(design='K%02d-R%03d'%(j,round(1000*R)),split=split,ratio=ratio,r_m=R,L_m=L,angle_deg=deg,wrist_z_m=u,travel_m=L+R-u,tilt_rad=b,dz_da_m_rad=v,d2z_da2_m_rad2=w)
data=list(rows());assert len(data)==9360
if dest.exists():
 with dest.open() as f:
  old=list(csv.DictReader(f));assert len(old)==len(data)
  for a,b in zip(old,data):
   for k,v in b.items():assert (abs(float(a[k])-v)<1e-10 if isinstance(v,(float,int)) else a[k]==v)
else:
 with dest.open('w',newline='') as f:
  wr=csv.DictWriter(f,fieldnames=list(data[0]));wr.writeheader();wr.writerows(data)
