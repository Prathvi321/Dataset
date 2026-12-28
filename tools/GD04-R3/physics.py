"""Recalculate GD04-R3 mass, kinematics, torque and timing examples in SI.
Only Python standard library. Rigid, frictionless, constant input speed. No rated loads.
"""
from kinematics import state,C,R
from math import pi,sin,cos,sqrt,atan2,hypot,radians,degrees,isclose
from pathlib import Path
import json,csv,io,itertools,sys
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
 mats=read(D/'materials_library.json')
 ass=read(D/'validation'/'solid_properties.json')
 rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
 bom={r['part_ref']:r['material_ref'] for r in csv.DictReader((D/'bom.csv').open())}
 masses=[];I={'input':0.,'output':0.}
 for r in rows:
  n=r['part_ref'];s=ass[n];g=r['motion_group'];rho=mats[bom[n]]['density_kg_m3']
  m=s['volume_mm3']*rho*1e-9
  x,y,z=[v+w for v,w in zip(s['centroid_mm'],r['translation_mm'])]
  j=s['inertia_at_centroid_mm5'][2][2]*rho*1e-15
  if g!='fixed':
   I[g]+=j+m*((x-(C if g=='output' else 0.))**2+y*y)*1e-6
  masses.append(m)
 return dict(mass_kg=sum(masses),J_input_kg_m2=I['input'],J_output_kg_m2=I['output'])
def instant(deg,rpm,resisting_Nm,total_output_J):
 """Ideal signed instantaneous quantities at prescribed constant positive speed."""
 a=radians(deg);w=rpm*pi/30
 theta,h,q,phase=state(a)
 r=hypot(C-R*cos(a),R*sin(a))*.001
 alpha=q*w*w if q is not None else None
 tc=total_output_J*alpha-resisting_Nm if phase=='index' else None
 ti=tc*h if tc is not None else 0.
 return dict(phase=phase,output_rad=theta,velocity_ratio=h,output_rad_s=h*w,output_rad_s2=alpha,
             input_Nm=ti,input_W=ti*w,pin_lever_m=r,slot_force_magnitude_N=None if tc is None else abs(tc)/r,
             stored_output_energy_J=.5*total_output_J*(h*w)**2)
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
 cases=[dict(case_id=f'C{k:02d}',**example(n/60,t,extra,p)) for k,(n,t,extra) in enumerate(itertools.product([10,20,30,60,90],[.05,.2,.5],[0.,.0005,.002]),1)]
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
 if len(sys.argv)>1:
  path=Path(sys.argv[1])
  if path.exists() or path.suffix!='.csv':raise ValueError('Use a new .csv path')
  store(path,seq)
 for r in cases:
  t=instant(0,r['input_rev_s']*60,r['resisting_torque_Nm'],r['total_output_inertia_kg_m2'])
  assert isclose(t['input_Nm'],r['midpoint_input_torque_Nm'])
  assert isclose(t['slot_force_magnitude_N'],r['midpoint_slot_force_abs_N'])
 checks=dict(cases=len(cases),max_absolute_work_error_J=max(abs(r['integrated_work_J']-r['net_work_per_index_J']) for r in cases),
   derivative_errors_excluding_switches=dict(max_first_error=err1,max_second_error=err2),
   sampled_clip_angles=len(seq),checks=['Midpoint torque and pin force','Inter-cycle angle continuity','Active slot collinearity','Numerical work per index','Instantaneous power balance'])
 store(D/'validation'/'physics_checks.json',checks)
 summary=dict(assumption='Rigid bodies, positive constant input speed, positive load opposing clockwise motion. Ideal centreline constraint. Co-rotating stack hardware. No friction, play, impact or elasticity. All loads are synthetic.',
  sources=['S01','S02','S03','S06','S07','S08','S09','S11'],masses=p,reference_case=case['case_id'],driver_arc_index_rad=pi/2,driver_arc_dwell_rad=3*pi/2,peak_speed_ratio_magnitude=1+sqrt(2),inertia_grid_midpoints=1800,
  switching='At entry and exit no unique acceleration exists. Pin reaction undefined. During dwell the ideal sector supports the external load and input torque is zero.')
 store(M/'physics.json',summary)
 print(summary,checks,case)
if __name__=='__main__':run()
