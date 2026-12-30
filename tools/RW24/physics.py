"""RW24 conditional calculations. No third-party packages. Supply a new CSV path for a time series."""
import json,sys,csv,itertools
from pathlib import Path
from math import radians,degrees,cos,sin,pi,isclose
from kinematics import state
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_007_ratchet_wrench_head'
def read(p):return json.loads(p.read_text())
def emit(p,obj):
 def eq(a,b):
  if isinstance(a,dict):assert a.keys()==b.keys();[eq(a[k],b[k]) for k in a]
  elif isinstance(a,list):assert len(a)==len(b);[eq(x,y) for x,y in zip(a,b)]
  elif isinstance(a,(int,float)):assert isclose(a,float(b),abs_tol=1e-10,rel_tol=1e-8)
  else:assert a==b
 if p.exists():
  eq(obj,list(csv.DictReader(p.open())) if p.suffix=='.csv' else read(p))
 elif p.suffix=='.csv':
  with p.open('x',newline='') as f:
   w=csv.DictWriter(f,fieldnames=obj[0]);w.writeheader();w.writerows(obj)
 else:p.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def props():
 mat=read(D/'materials_library.json')
 ids=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
 bom={x['part_ref']:x['material_ref'] for x in csv.DictReader((D/'bom.csv').open())}
 geo=read(D/'validation'/'solid_properties.json')
 mass=0.;S=[0.]*3;J=0.;Jo=0.
 for a in ids:
  n=a['part_ref'];s=geo[n];rho=mat[bom[n]]['density_kg_m3'];m=s['volume_mm3']*rho*1e-9
  pos=[(x+y)/1000 for x,y in zip(a['translation_mm'],s['centroid_mm'])]
  mass+=m;S=[x+m*y for x,y in zip(S,pos)]
  polar=s['inertia_at_centroid_mm5'][2][2]*rho*1.e-15+m*(pos[0]**2+pos[1]**2)
  J+=polar
  if a['motion_group']=='rotor':Jo+=polar
 return dict(mass_kg=mass,centroid_m=[v/mass for v in S],engaged_Izz_kg_m2=J,rotor_Izz_kg_m2=Jo)
def spring(name,stroke):
 d=read(D/'parts_library'/name/'part_base.json')['dimensions_mm_unless_labelled']
 wire=d['wire_d'];dm=d['mean_d'];n=d['turns'];u=d['assumed_free_length']-d['installed_length']
 G=read(D/'materials_library.json')['wire']['shear_modulus_N_mm2']
 k=G*wire**4/(8*dm**3*n);c=dm/wire;K=(4*c-1)/(4*c-4)+.615/c
 return dict(index=c,rate_N_per_mm=k,precompression_mm=u,preload_N=k*u,extra_travel_mm=stroke,
  compressed_force_N=k*(u+stroke),added_strain_energy_J=.5*k*((u+stroke)**2-u**2)/1000,
  wahl_factor=K,estimated_max_wire_shear_MPa=K*8*k*(u+stroke)*dm/(pi*wire**3))
def flank_rotation():
 left=0;right=radians(5)
 for _ in range(55):
  t=(left+right)/2
  if 4.75*cos(t)+4.2*sin(t)<4.81:left=t
  else:right=t
 return degrees(right)
def scenarios():
 for j,(arm,f,hz) in enumerate(itertools.product([60,75,90],[10,20,35,50,65],[.25,.5,1]),1):
  torque=arm*f/1000;force=torque/.019025;w=torque*pi/12
  yield dict(case_id='C%02d'%j,effort_radius_mm=arm,tangential_N=f,cycles_per_s=hz,ideal_torque_Nm=torque,
   single_tooth_N=force,nominal_face_average_MPa=force/(7.9*2.45),output_work_per_cycle_J=w,mean_output_W=w*hz,
   mean_output_rpm=60*hz/24,cycle_s=1/hz,drive_duration_s=.4/hz,peak_output_rad_s=(pi/12)*pi*hz/.8)
def run():
 cases=list(scenarios());p=spring('p07_return_spring',2.71)
 data=dict(scope='Ideal tangential effort, single fully loaded face, constant resisting torque during the drive, external restraint on return. Neglect inertia and friction in the force grid. Spring estimates use all turns as active. Detent compression describes a hypothetical flush ball. No ratings.',
   reference_case='C23',mass_model=props(),face_lever_mm=19.025,nominal_loaded_area_mm2=7.9*2.45,
   centred_square_one_sided_play_deg=flank_rotation(),return_spring=p,detent_spring=spring('p12_detent_spring',.55))
 emit(M/'physics.json',data);emit(M/'scenarios.csv',cases)
 trace=[]
 for i in range(1921):
  t=i/240;r=state(t);s=r['lift_mm']
  trace.append(dict(time_s=t,**r,spring_length_mm=17-s,spring_N=p['preload_N']+s*p['rate_N_per_mm']))
  if i:assert r['output_deg']>=trace[-2]['output_deg']-1e-10
  assert 0<=s<=2.711
 assert abs(trace[-1]['output_deg']-60)<1e-8
 workerr=0
 for c in cases:
  w=sum(c['ideal_torque_Nm']*radians(b['output_deg']-a['output_deg']) for a,b in zip(trace[:480],trace[1:481]))
  workerr=max(workerr,abs(w-c['output_work_per_cycle_J']))
  assert isclose(c['mean_output_W'],c['ideal_torque_Nm']*c['mean_output_rpm']*2*pi/60)
 assert workerr<1e-10
 emit(D/'validation'/'physics_checks.json',dict(cases=len(cases),max_absolute_work_error_J=workerr,sampled_times=len(trace),tests=['Output monotonicity','Bounded pawl travel','Integrated work per step','Power from mean speed']))
 if len(sys.argv)>1:
  path=Path(sys.argv[1]);assert path.suffix=='.csv' and not path.exists()
  emit(path,trace)
 print(data,cases[22])
if __name__=='__main__':run()
