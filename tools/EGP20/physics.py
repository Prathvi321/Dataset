"""Recompute all EGP20 research examples. The outputs are estimates, not empirical performance data."""
from math import pi,sin,cos,sqrt,radians,isclose
from pathlib import Path
from itertools import product
import csv,json
ROOT=Path(__file__).resolve().parents[1]
M=ROOT/'machines'/'machine_002_external_gear_pump'
def gear():
    z=20;m=.002;alpha=radians(20);width=.016;r=m*z/2;ra=r+m;rf=r-1.25*m;rb=r*cos(alpha)
    pb=pi*m*cos(alpha);length=2*sqrt(ra**2-rb**2)-2*r*sin(alpha)
    k=1.0
    d=2*pi*width*(ra**2-r**2-k*pb**2/12)
    # Independent midpoint quadrature over the symmetric line-of-action interval.
    n=10000
    mean=sum(ra**2-r**2-((i+.5)/n-.5)**2*pb**2 for i in range(n))/n
    assert isclose(d,2*pi*width*mean,rel_tol=1e-9)
    annulus=pi*width*(ra**2-rf**2)
    return dict(teeth_per_gear=z,module_m=m,pressure_angle_rad=alpha,gear_face_width_m=width,pitch_radius_m=r,
        outside_radius_m=ra,root_radius_m=rf,base_radius_m=rb,centre_distance_m=2*r,
        circular_pitch_m=pi*m,base_pitch_m=pb,nominal_contact_path_m=length,
        nominal_transverse_contact_ratio=length/pb,assumed_engagement_coefficient=k,
        estimated_displacement_m3_per_rev=d,alternative_annulus_estimate_m3_per_rev=annulus)
def example(g,n,dp,ev,em):
    d=g['estimated_displacement_m3_per_rev'];z=g['teeth_per_gear']
    w=2*pi*n;qt=d*n;q=ev*qt;T=dp*d/(2*pi*em);pin=w*T;ph=dp*q
    assert isclose(pin*ev*em,ph,rel_tol=1e-12)
    assert isclose(T*2*pi*em,dp*d,rel_tol=1e-12)
    assert isclose(q*60000,d*1e6*(n*60)*ev/1000,rel_tol=1e-12)
    assert pin>=ph and qt>=q
    return dict(speed_rev_s=n,delta_p_Pa=dp,assumed_eta_v=ev,assumed_eta_hm=em,omega_rad_s=w,
        ideal_flow_m3_s=qt,delivered_flow_m3_s=q,volume_deficit_m3_s=qt-q,drive_torque_Nm=T,
        shaft_power_W=pin,hydraulic_power_W=ph,loss_power_W=pin-ph,overall_efficiency=ph/pin,
        mesh_frequency_Hz=z*n,pitch_velocity_m_s=w*g['pitch_radius_m'])
def run():
    g=gear();ex=example(g,25,3e6,.9,.88)
    cases=[dict(case_id='C%02d'%(i+1),evidence='assumption_based_calculation',**example(g,n,p,e,h)) for i,(n,p,(e,h)) in enumerate(product([12.5,25,37.5],[1e6,3e6,5e6],[(.82,.8),(.9,.88),(.95,.92)]))]
    data=dict(model='Equal spur gears, ideal symmetric engagement approximation. k = 1 is a scenario assumption. No operating rating.',sources=['S03','S04','S05','S06'],geometry=g,reference_case=ex,relations=dict(D='2*pi*b*(ra**2 - r**2 - k*pb**2/12)',Q='D*n*eta_v',T='delta_p*D/(2*pi*eta_hm)',P_in='2*pi*n*T',P_hyd='delta_p*Q',mesh_frequency='z*n'),sweep='Synthetic design grid of independent inputs. Not measurements or an efficiency map.')
    target=M/'physics.json';csv_path=M/'synthetic_scenarios.csv'
    if target.exists():
        ref=json.loads(target.read_text())
        for name in ['geometry','reference_case']:
            for key,value in data[name].items():assert isclose(value,ref[name][key],rel_tol=1e-10)
        with csv_path.open() as f:
            rows=list(csv.DictReader(f));assert len(rows)==len(cases)
            for exp,actual in zip(cases,rows):
                for k,v in exp.items():
                    if type(v)==str:assert actual[k]==v
                    else:assert isclose(float(actual[k]),v,rel_tol=1e-10,abs_tol=1e-15)
    else:
        target.write_text(json.dumps(data,indent=2)+'\n')
        with csv_path.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(cases[0]));w.writeheader();w.writerows(cases)
    print('Verified',len(cases),'synthetic cases, reference case and displacement integral')
    print(json.dumps(data,indent=2))
if __name__=='__main__':run()
