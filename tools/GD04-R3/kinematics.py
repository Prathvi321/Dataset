"""Four-slot ideal Geneva law. Input and output are positive counterclockwise viewed from +Z."""
import math
C=40*math.sqrt(2)
R=40.
def state(a):
    """Unwrapped radians -> (wheel radians, dtheta/da, d²theta/da² or None, phase)."""
    k=math.floor((a+math.pi)/math.tau)
    x=a-k*math.tau
    t=math.pi/4
    near=abs(abs(x)-t)<1e-11
    if near or abs(x)>t:
        return -k*math.pi/2-math.copysign(t,x),0.,None if near else 0.,('entry' if x<0 else 'exit') if near else 'dwell'
    m=math.sqrt(2);u=math.cos(x);v=math.sin(x);h=m*m+1-2*m*u
    return -math.atan2(v,m-u)-k*math.pi/2,(1-m*u)/h,m*(m*m-1)*v/h**2,'index'
def wheel_angle_rad(driver_deg):
    return state(math.radians(driver_deg))[0]
def transform(translation,group,driver_deg):
    if group=='fixed':return translation,[0,0,0,1]
    a=math.radians(driver_deg) if group=='input' else wheel_angle_rad(driver_deg)
    x,y,z=translation;cx=0 if group=='input' else C
    c,s=math.cos(a),math.sin(a)
    return [cx+(x-cx)*c-y*s,(x-cx)*s+y*c,z],[0,0,math.sin(a/2),math.cos(a/2)]
