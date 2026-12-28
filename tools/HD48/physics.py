"""HD48 replay. Python standard library. Provide --generate to populate missing results."""
from pathlib import Path
import sys,json,csv,itertools,math
from math import pi,tan,sin,cos,radians,atan2,hypot,isclose
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_006_hand_drill';Q=D/'validation'
def read(p):return json.loads(p.read_text())
def store(p,data):
 if not p.exists():
  if '--generate' not in sys.argv:raise FileNotFoundError(p)
  if p.suffix=='.csv':
   with p.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
  else:p.write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
 def equal(a,b):
  if isinstance(a,dict):
   assert set(a)==set(b)
   for k in a:equal(a[k],b[k])
  elif isinstance(a,list):
   assert len(a)==len(b)
   for x,y in zip(a,b):equal(x,y)
  elif isinstance(a,str):assert a==b
  else:assert isclose(a,float(b),rel_tol=1e-8,abs_tol=1e-11)
 equal(data,list(csv.DictReader(p.open())) if p.suffix=='.csv' else read(p))
def run():
 mats=read(D/'materials_library.json')
 props=read(Q/'solid_properties.json');rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
 bom={r['part_ref']:r for r in csv.DictReader((D/'bom.csv').open())}
 masses={};Jw=Jo=0.;R=.062
 for p in rows:
  n=p['part_ref'];s=props[n];g=p['motion_group'];rho=mats[bom[n]['material']]['density_kg_m3']
  m=rho*s['volume_mm3']*1e-9
  x,y,z=[(t+w)*.001 for t,w in zip(p['translation_mm'],s['centroid_mm'])]
  I=s['inertia_at_centroid_mm5']
  if g=='wheel':Jw+=I[1][1]*rho*1e-15+m*(x*x+z*z)
  if g=='output':Jo+=I[2][2]*rho*1e-15+m*(x*x+y*y)
  masses[g]=masses.get(g,0)+m
 ratio=48/16;module=.002;rw=48*module/2;rp=16*module/2
 dw=atan2(rw,rp);dp=pi/2-dw;phi=radians(20);L=hypot(rw,rp);face=.010;k=1-.5*face/L
 J=Jw+ratio**2*Jo+masses['grip']*R**2
 assert isclose(rw*k,ratio*rp*k)
 model=dict(scope='Synthetic steady, tangential input. Efficiencies and feed are independent examples. Gear loads use ideal mean-radius transfer before losses. No workpiece or cutting resistance model. The bit diameter and prescribed feed give only geometric rates.',module_m=module,teeth_wheel=48,teeth_pinion=16,speed_multiplier=ratio,pitch_angles_rad=[dw,dp],outer_cone_distance_m=L,face_width_m=face,mean_pitch_radii_m=[rw*k,rp*k],virtual_teeth=[48/cos(dw),16/cos(dp)],pressure_angle_rad=phi,addendum_m=.0017,dedendum_m=.00225,arc_thinning_each_gear_m=.00018,hand_radius_m=R,bit_diameter_m=.004,assumed_feed_m_per_rev=.00005,group_mass_kg=masses,total_mass_kg=sum(masses.values()),wheel_group_Iyy_kg_m2=Jw,output_group_Izz_kg_m2=Jo,effective_input_inertia_kg_m2=J,reference_case='C23')
 store(M/'physics.json',model)
 cases=[];energy_error=0.
 for i,(n,F,eta) in enumerate(itertools.product([10,15,20,30,45],[5,15,30],[.65,.80,.95]),1):
  wi=n*pi/30;wo=wi*ratio;Ti=F*R;To=Ti*eta/ratio;Pi=Ti*wi;Po=To*wo;ft=Ti/(rw*k)
  case=dict(case_id='C%02d'%i,crank_rpm=n,tangential_hand_N=F,efficiency=eta,spindle_rpm=ratio*n,crank_torque_Nm=Ti,spindle_torque_Nm=To,input_W=Pi,output_W=Po,loss_W=Pi-Po,hand_speed_m_s=wi*R,bit_rim_speed_m_s=wo*.002,nominal_feed_m_s=wo/(2*pi)*.00005,mesh_frequency_Hz=n*48/60,ideal_gear_tangent_N=ft,ideal_wheel_radial_N=ft*tan(phi)*cos(dw),ideal_wheel_axial_N=ft*tan(phi)*sin(dw),kinetic_energy_J=.5*J*wi*wi)
  assert isclose(n*48/60,case['spindle_rpm']*16/60)
  assert isclose(2*pi*Ti*eta,2*pi*ratio*To)
  assert isclose(ft*rp*k,To/eta)
  energy_error=max(energy_error,abs(eta*Pi-Po))
  cases.append(case)
 store(M/'scenarios.csv',cases)
 store(Q/'physics_checks.json',dict(cases_checked=len(cases),max_power_balance_error_W=energy_error,checks=['Input and output mesh frequency match','Per-turn work includes the assumed efficiency','Mean-radius ideal pinion torque equals output torque divided by efficiency']))
 print(model);print(cases[22])
if __name__=='__main__':run()
