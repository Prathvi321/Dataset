"""Recalculate SC50 mass, kinematics, torque and timing examples in SI.
Only Python standard library. Rigid, frictionless, constant input speed. No rated loads.
"""
from kinematics import state,r,l,bore
from math import pi,sin,cos,sqrt,atan2,hypot,radians,degrees,isclose
from pathlib import Path
import json,csv,io,itertools
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_004_piston_crank'
def read(p):return json.loads(p.read_text())
def store(p,data):
 def same(a,b):
  if type(a)==dict:assert a.keys()==b.keys();[same(a[k],b[k]) for k in a]
  elif type(a)==list:assert len(a)==len(b);[same(x,y) for x,y in zip(a,b)]
  elif type(a) in (int,float):assert isclose(a,b,rel_tol=1e-8,abs_tol=1e-11),(a,b)
  else:assert a==b
 if p.suffix=='.csv':
  s=io.StringIO();w=csv.DictWriter(s,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
  if p.exists():
   rows=list(csv.DictReader(p.open()))
   assert len(rows)==len(data)
   for a,b in zip(rows,data):
    for k,v in b.items():
     if isinstance(v,(int,float)):same(float(a[k]),v)
     else:assert a[k]==('' if v is None else v)
  else:p.write_text(s.getvalue())
 elif p.exists():same(data,read(p))
 else:p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def props():
 mats=read(D/'materials_library.json');parts=read(M/'machine_metadata.json')['parts']
 masses=[]
 for p,s in zip(parts,read(D/'validation'/'step.json')):
  assert p['instance_id']==s['instance_id']
  rho=mats[p['material_ref']]['density_kg_m3']
  x,y,z=[i*.001 for i in s['centroid_mm']]
  masses.append(dict(instance_id=p['instance_id'],motion_group=p['motion_group'],material_ref=p['material_ref'],mass_kg=rho*s['volume_mm3']*1e-9,centroid_m=[x,y,z],Iyy_centroid_kg_m2=s['inertia_at_centroid_mm5'][1][1]*rho*1e-15))
 store(M/'mass_properties.json',masses)
 groups={}
 for g in ('fixed','slider','crank','rod','all'):
  rows=[p for p in masses if g=='all' or p['motion_group']==g]
  m=sum(a['mass_kg'] for a in rows)
  c=[sum(a['centroid_m'][i]*a['mass_kg'] for a in rows)/m for i in range(3)]
  j=sum(a['Iyy_centroid_kg_m2']+a['mass_kg']*sum((a['centroid_m'][k]-c[k])**2 for k in [0,2]) for a in rows)
  groups[g]=dict(mass_kg=m,centroid_at_TDC_m=c,Iyy_centroid_kg_m2=j,I_about_main_axis_TDC_kg_m2=j+m*(c[0]**2+c[2]**2))
 return groups
G=props()
assert abs(G['rod']['centroid_at_TDC_m'][0])<1e-8
lam=(G['rod']['centroid_at_TDC_m'][2]-r)/l
jr=G['rod']['Iyy_centroid_kg_m2'];jc=G['crank']['I_about_main_axis_TDC_kg_m2']
ms=G['slider']['mass_kg'];mr=G['rod']['mass_kg']
A=pi*bore**2/4
def solve(a,w,p,extra):
 x,z,u,v,aa,b,db,ddb=state(a)
 Xv,Xa=(1-lam)*z,-(1-lam)*x
 Zv,Za=-(1-lam)*x+lam*v,-(1-lam)*z+lam*aa
 K=.5*w*w*(jc+(ms+extra)*v*v+mr*(Xv**2+Zv**2)+jr*db**2)
 I=w*w*((ms+extra)*v*aa+mr*(Xv*Xa+Zv*Za)+jr*db*ddb)
 F=p*A
 return dict(crankpin_x_m=x,crankpin_z_m=z,wrist_z_m=u,crown_z_m=u+.022,drop_from_tdc_m=r+l-u,slider_vz_m_s=w*v,slider_az_m_s2=w*w*aa,rod_tilt_rad=b,rod_rate_rad_s=w*db,rod_accel_rad_s2=w*w*ddb,kinetic_energy_J=K,inertia_drive_Nm=I,axial_assist_Nm=-F*v,drive_Nm=I+F*v,static_rod_compression_N=F/cos(b),static_side_magnitude_N=F*abs(sin(b)/cos(b)))
def run():
 steps=1440
 traj=[dict(frame=i,t_s=i/240,crank_deg=i/2,**solve(radians(i/2),2*pi/3,0.,0.)) for i in range(1441)]
 store(M/'trajectories.csv',traj)
 cases=[];workerr=0.;slopeerr=0.;velerr=0.;accerr=0.;grid=2*pi/steps
 for idx,(n,p,extra) in enumerate(itertools.product([60,120,300,600,900],[0,50000,150000],[0,.05,.2]),1):
  w=n*pi/30;rows=[dict(t_s=i*grid/w,crank_deg=i*360/steps,**solve(i*grid,w,p,extra)) for i in range(steps+1)]
  def peak(k):return max(rows,key=lambda a:abs(a[k]))
  def integ(k,num):return grid*(sum(a[k] for a in rows[1:num])+.5*(rows[0][k]+rows[num][k]))
  workerr=max(workerr,abs(integ('drive_Nm',steps)),abs(integ('axial_assist_Nm',steps//2)-p*A*2*r))
  if idx==23:
   store(M/'reference_cycle_C23.csv',rows)
   for i,s in enumerate(rows[:-1]):
    t=i*grid;h=.00001
    low,high=[solve(a,w,p,extra) for a in [t-h,t+h]]
    diff=lambda k:(high[k]-low[k])/(2*h)
    slopeerr=max(slopeerr,abs(diff('kinetic_energy_J')-s['inertia_drive_Nm']))
    velerr=max(velerr,abs(w*diff('wrist_z_m')-s['slider_vz_m_s']))
    accerr=max(accerr,abs(w*diff('slider_vz_m_s')-s['slider_az_m_s2']))
  cases.append(dict(case_id='C%02d'%idx,rpm=n,uniform_equivalent_Pa=p,extra_slider_kg=extra,period_s=60/n,axial_force_down_N=p*A,mean_abs_speed_m_s=4*r*n/60,peak_abs_speed_m_s=abs(peak('slider_vz_m_s')['slider_vz_m_s']),peak_abs_accel_m_s2=abs(peak('slider_az_m_s2')['slider_az_m_s2']),peak_static_rod_compression_N=peak('static_rod_compression_N')['static_rod_compression_N'],peak_static_side_N=peak('static_side_magnitude_N')['static_side_magnitude_N'],peak_abs_inertia_drive_Nm=abs(peak('inertia_drive_Nm')['inertia_drive_Nm']),peak_abs_assist_Nm=abs(peak('axial_assist_Nm')['axial_assist_Nm']),min_drive_Nm=min(a['drive_Nm'] for a in rows),max_drive_Nm=max(a['drive_Nm'] for a in rows),max_energy_J=peak('kinetic_energy_J')['kinetic_energy_J'],kinetic_swing_J=peak('kinetic_energy_J')['kinetic_energy_J']-min(a['kinetic_energy_J'] for a in rows),axial_downstroke_work_J=2*r*p*A))
 assert workerr<3e-5 and slopeerr<1e-7 and velerr<1e-7 and accerr<1e-6
 store(M/'scenarios.csv',cases)
 store(D/'validation'/'dynamics.json',dict(cases=len(cases),samples_per_cycle=steps+1,reference='C23',max_abs_dK_dtheta_error_Nm=slopeerr,max_abs_velocity_error_m_s=velerr,max_abs_acceleration_error_m_s2=accerr,max_abs_work_error_J=workerr,check='Central differences with step 1e-5 rad in C23. Trapezoid check over all 45 runs for full-cycle drive work and downstroke axial work.'))
 store(M/'physics.json',dict(units='SI except columns ending deg and rpm',model='Constant speed. Bilateral joints, rigid bodies, no friction, gravity, losses, deformation or angular acceleration of the crank. F = p A is a constant external downward force surrogate on both strokes. Static rod and guide magnitudes exclude inertia. No gas cycle, safe speed, stress or measured output is implied.',geometry=dict(r_m=r,L_m=l,bore_m=bore,stroke_m=2*r,bore_area_m2=A,swept_volume_m3=2*r*A,rod_crank_ratio=l/r,max_rod_tilt_rad=state(pi/2)[5]*-1,rod_com_fraction_from_big_end=lam),groups=G,reference_case=cases[22],scenario_increment_deg=360/steps,trajectory_rpm=20))
 print(G);print(cases[22])
if __name__=='__main__':run()
