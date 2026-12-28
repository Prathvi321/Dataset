"""SC50. Y-axis crank. Reference 0 at top dead centre. SI lengths in state(), mm in transform()."""
from math import sin, cos, sqrt, asin, radians
r=.020
l=.080
bore=.050
def state(a):
    """Radians to crankpin x,z, wrist centre z, its first two angle derivatives, rod tilt and its derivatives."""
    s,c=sin(a),cos(a)
    x=r*s;z=r*c;h=sqrt(l*l-x*x)
    u=z+h
    v=-x-x*z/h
    w=-z-(z*z-x*x)/h-(x*z)**2/h**3
    b=-asin(x/l);db=-z/h;ddb=x/h-x*z*z/h**3
    return x,z,u,v,w,b,db,ddb
def transform(t,group,deg,q0=(0,0,0,1)):
    if group=='fixed':return list(t),list(q0)
    a=radians(deg);x,z,u,_,_,b,_,_=state(a)
    tx,ty,tz=t
    if group=='slider':return [tx,ty,tz+1000*(u-r-l)],[0,0,0,1]
    if group=='rod':
        tz-=1000*r;angle=b;ox=1000*x;oz=1000*z
    else:
        assert group=='crank'
        angle=a;ox=oz=0
    co=cos(angle);si=sin(angle)
    return [ox+co*tx+si*tz,ty,oz-si*tx+co*tz],[0,sin(angle/2),0,cos(angle/2)]
