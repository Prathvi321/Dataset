"""Recalculate GD04-R2 mass, kinematics, torque and timing examples in SI.
Only Python standard library. Rigid, frictionless, constant input speed. No rated loads.
"""
from kinematics import state,C,R
from math import pi,sin,cos,sqrt,atan2,hypot,radians,degrees,isclose
from pathlib import Path
import json,csv,io,itertools
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_003_geneva_drive'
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
 mats=read(D/'materials_library.json');meta=read(M/'machine_metadata.json')
 ass=read(D/'validation'/'step.json')
 masses=[];I={'input':0.,'output':0.}
 for r,s in zip(meta['parts'],ass):
  assert s['instance_id']==r['instance_id']
  g=r['motion_group'];rho=mats[r['material_ref']]['density_kg_m3']
  m=s['volume_mm3']*rho*1e-9
  x,y,z=s['centroid_mm'];j=s['inertia_at_centroid_mm5'][2][2]*rho*1e-15
  pivot=None
  if g!='fixed':
   pivot=j+m*((x-r['pivot_mm'][0])**2+y*y)*1e-6
   I[g]+=pivot
  masses.append(dict(instance_id=r['instance_id'],group=g,material_ref=r['material_ref'],density_kg_m3=rho,mass_kg=m,centroid_x_m=x/1000,centroid_y_m=y/1000,centroid_z_m=z/1000,Izz_centroid_kg_m2=j,Izz_about_shaft_kg_m2=pivot))
 store(M/'mass_properties.csv',masses)
 return dict(mass_kg=sum(a['mass_kg'] for a in masses),J_input_kg_m2=I['input'],J_output_kg_m2=I['output'])
def example(n,T,Jextra,props):
 # n in rev/s. T acts CCW against the negative output travel.
 w=2*pi*n;J=Jextra+props['J_output_kg_m2'];N=1800;dx=pi/2/N
 pos=[];energy=0.
 for i in range(N):
  a=-pi/4+(i+.5)*dx;t,h,q,ph=state(a)
  rho=hypot(C-R*cos(a),R*sin(a))*.001
  alpha=q*w*w;tw=J*alpha-T;tin=tw*h;fn=tw/rho
  assert abs(tin*w-(J*alpha-T)*(w*h))<1e-9
  energy+=tin*dx
  pos.append((abs(h*w),abs(alpha),tin,abs(fn),abs(tin)/.034))
 assert isclose(energy,T*pi/2,rel_tol=2e-6)
 return dict(input_rev_s=n,resisting_torque_Nm=T,added_inertia_kg_m2=Jextra,total_output_inertia_kg_m2=J,
   cycle_s=1/n,index_s=.25/n,dwell_s=.75/n,mean_output_rad_s=-w/4,
   peak_speed_abs_rad_s=w*(1+sqrt(2)),sampled_peak_acceleration_abs_rad_s2=max(x[1] for x in pos),
   sampled_max_input_torque_Nm=max(x[2] for x in pos),sampled_min_input_torque_Nm=min(0,min(x[2] for x in pos)),
   sampled_peak_slot_force_abs_N=max(x[3] for x in pos),sampled_peak_handle_force_abs_N=max(x[4] for x in pos),
   net_work_per_index_J=T*pi/2,mean_power_W=T*pi/2*n,
   midpoint_input_torque_Nm=T*(1+sqrt(2)),midpoint_slot_force_abs_N=T/((C-R)*.001),integrated_work_J=energy)
def run():
 p=props()
 cases=[dict(case_id=f'C{k:02d}',basis='hypothetical_constant_speed',**example(n/60,t,extra,p)) for k,(n,t,extra) in enumerate(itertools.product([10,20,30,60,90],[.05,.2,.5],[0.,.0005,.002]),1)]
 store(M/'scenarios.csv',cases)
 case=next(r for r in cases if r['input_rev_s']==.5 and r['resisting_torque_Nm']==.2 and r['added_inertia_kg_m2']==.0005)
 seq=[];err1=err2=0.
 for i in range(2881):
  a=radians(-90+.5*i);w=2*pi/3
  t,h,q,phase=state(a)
  assert isclose(state(a+2*pi)[0],t-pi/2,abs_tol=1e-10)
  if i:assert -0.022<t-seq[-1]['wheel_rad']<=1.e-10
  if q is not None:
   eps=1e-6;b=state(a+eps);c=state(a-eps)
   err1=max(err1,abs((b[0]-c[0])/(2*eps)-h))
   err2=max(err2,abs((b[1]-c[1])/(2*eps)-q))
  x=R*cos(a);y=R*sin(a)
  if phase!='dwell':
   u=atan2(y,x-C)-t
   assert abs(sin(4*u))<1e-10
  seq.append(dict(time_s=i/240,driver_rad=a,wheel_rad=t,phase=phase,ratio=h,d2theta_da2=q,output_rad_s=h*w,output_rad_s2=None if q==None else q*w*w,pin_x_m=x*.001,pin_y_m=y*.001,pin_radius_from_output_m=hypot(x-C,y)*.001))
 assert err1<1e-7 and err2<1e-6 and isclose(seq[-1]['wheel_rad']-seq[0]['wheel_rad'],-2*pi)
 store(M/'trajectories.csv',seq)
 summary=dict(assumption='Conditional rigid-body calculation at constant input speed. No friction, compliance, play, impact or test data. Modelled stack parts co-rotate. The slot reaction is the ideal force required to enforce the constraint.',sources=['S01','S02','S03','S06','S07','S08','S09','S11'],masses=p,reference_case=case,driver_arc_index_rad=pi/2,driver_arc_dwell_rad=3*pi/2,peak_speed_ratio_magnitude=1+sqrt(2),inertia_grid_midpoints=1800,derivative_check_excludes_switches=dict(max_first_error=err1,max_second_error=err2),trajectory='20 rpm illustration. Acceleration at switching instants is undefined and left blank. Scenario grid is independent.')
 store(M/'physics.json',summary)
 print(json.dumps(summary,indent=2))
if __name__=='__main__':run()
