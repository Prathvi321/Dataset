"""Recalculate TC60 mass, kinematics, torque and timing examples in SI.
Only Python standard library. Prescribed motion, frictionless quasi-static point contact. No rated loads.
"""
from kinematics import state,raw,A,D0,drive,limit,dead
from math import pi,sin,cos,sqrt,atan2,hypot,radians,degrees,isclose
from pathlib import Path
import json,csv,io,itertools
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_005_toggle_clamp'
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
  masses.append(dict(instance_id=p['instance_id'],motion_group=p['motion_group'],material_ref=p['material_ref'],mass_kg=rho*s['volume_mm3']*1e-9,centroid_m=[x*.001 for x in s['centroid_mm']],Iyy_centroid_kg_m2=s['inertia_at_centroid_mm5'][1][1]*rho*1e-15))
 store(M/'mass_properties.json',masses)
 groups={}
 for g in ('fixed','handle','arm','link','all'):
  rows=[p for p in masses if g=='all' or p['motion_group']==g]
  m=sum(a['mass_kg'] for a in rows)
  c=[sum(a['centroid_m'][i]*a['mass_kg'] for a in rows)/m for i in range(3)]
  j=sum(a['Iyy_centroid_kg_m2']+a['mass_kg']*sum((a['centroid_m'][k]-c[k])**2 for k in [0,2]) for a in rows)
  groups[g]=dict(mass_kg=m,centroid_locked_m=c,Iyy_centroid_kg_m2=j)
 return groups
def cross(u,v):return u[0]*v[1]-u[1]*v[0]
def sub(u,v):return (u[0]-v[0],u[1]-v[1])
def solve(ang,H=.014,k=0,L=.075):
 t=radians(ang)
 B,C,u,v,F=state(t)
 AB=sub(B,A);DC=sub(C,D0);K=sub(C,B)
 ratio=cross(AB,K)/cross(DC,K)
 lever=abs(cross(DC,K))/26000
 x,z=F[0]*.001,F[1]*.001
 rate=x*ratio
 if abs(rate)<1e-12:rate=0.
 delta=max(0,H-z)
 force=k*delta
 ext=-force*rate
 pair=abs(x*force/lever)
 return dict(handle_deg=ang,arm_rad=u,link_rotation_rad=v,Bx_m=B[0]*.001,Bz_m=B[1]*.001,Cx_m=C[0]*.001,Cz_m=C[1]*.001,pad_x_m=x,pad_z_m=z,arm_ratio=ratio,pad_slope_m_rad=rate,ideal_force_ratio=L/abs(rate) if rate else None,compression_m=delta,normal_force_N=force,balance_torque_Nm=ext,tangential_effort_N=ext/L,link_pair_axial_abs_N=pair,each_plate_axial_abs_N=pair/2,energy_J=.5*k*delta**2)
def run():
 G=props();ts=[]
 for i in range(1441):
  sec=i/240;ang=drive(sec);w=radians(limit)*pi/6*sin(pi*sec/3)
  p=solve(ang)
  ts.append(dict(sample=i,time_s=sec,handle_rate_rad_s=w,pad_vz_m_s=w*p['pad_slope_m_rad'],**p))
 store(M/'trajectories.csv',ts)
 cases=[];err=workerr=0.
 for j,(H,k,L) in enumerate(itertools.product([.0141,.0142,.0143,.0144,.0145],[100000,200000,300000],[.060,.075,.090]),1):
  run=[solve(i/20,H,k,L) for i in range(1501)]
  lock=run[0];toggle=run[80]
  energy=toggle['energy_J']-lock['energy_J']
  cases.append(dict(case_id=f'C{j:02d}',equivalent_work_height_m=H,system_stiffness_N_m=k,hand_radius_m=L,locked_force_N=lock['normal_force_N'],peak_force_N=toggle['normal_force_N'],contact_end_deg=max(x['handle_deg'] for x in run if x['normal_force_N']>0),peak_abs_effort_N=max(abs(x['tangential_effort_N']) for x in run),release_energy_J=energy,stop_torque_Nm=lock['balance_torque_Nm'],stop_normal_N=lock['balance_torque_Nm']/.017,peak_link_pair_axial_N=max(x['link_pair_axial_abs_N'] for x in run)))
  for end in [80,1500]:
   w=radians(.05)*sum((p['balance_torque_Nm']+q['balance_torque_Nm'])/2 for p,q in zip(run[:end],run[1:end+1]))
   workerr=max(workerr,abs(w-run[end]['energy_J']+lock['energy_J']))
  if j==23:
   store(M/'reference_cycle_C23.csv',run+run[-2::-1])
   for p in run:
    t=radians(p['handle_deg']);h=1e-6
    diff=(state(t+h)[4][1]-state(t-h)[4][1])*.001/(2*h)
    err=max(err,abs(diff-p['pad_slope_m_rad']))
   assert toggle['ideal_force_ratio']==None and toggle['balance_torque_Nm']==0 and lock['balance_torque_Nm']>0
 assert err<1e-7 and workerr<.0001
 store(M/'scenarios.csv',cases)
 store(D/'validation'/'dynamics.json',dict(cases=45,reference='C23',max_abs_height_slope_error_m_rad=err,max_abs_work_error_J=workerr,checks='Centred difference of pad height at all 1501 opening angles. Compare integrated balance torque with spring energy change from lock to toggle and from lock to open in all 45 cases.'))
 store(M/'physics.json',dict(units='SI unless named',groups=G,reference_case=cases[22],scope='Frictionless quasi-static point spring at the pad sole centre, no inertia or gravity. H is equivalent work height. Positive torque opens the clamp. Balance torque is supplied by the stop at lock or an actuator away from it. Ideal force ratio is null at dead centre. Excludes distributed footprint, wear, thread friction and hardware ratings.',motion='Free, prescribed opening and return in six seconds. No workpiece body included.',geometry=dict(AD_m=.040,AB_m=.024,BC_m=.026,DC_m=.030,spindle_reach_m=.060,closed_sole_m=.014,over_centre_rad=radians(4)),scenario_increment_deg=.05))
 print(G);print(cases[22]);print(err,workerr)
if __name__=='__main__':run()
