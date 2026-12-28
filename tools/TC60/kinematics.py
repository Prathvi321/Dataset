"""TC60. mm and radians internally. Positive CCW as seen from negative Y, axis -Y."""
from math import pi,cos,sin,atan2,hypot,acos,radians,degrees
A=(-40.,40.);D0=(0.,40.);a=24.;b=26.;c=30.;reach=60.;drop=26.
limit=75.;dead=4.
phases=[0,4,10,20,35,50,65,75]
def rotate(pt,t):
 x,z=pt;return x*cos(t)-z*sin(t),x*sin(t)+z*cos(t)
def raw(t):
 alpha=atan2(30,40)+t-radians(dead)
 x=A[0]+a*cos(alpha);z=a*sin(alpha)
 d=hypot(x,z)
 q=atan2(z,x)-acos((c*c+d*d-b*b)/(2*c*d))-pi/2
 cx,cz=-c*sin(q),c*cos(q)
 beta=atan2(cz-z,cx-x)
 return (x,z+40),(cx,cz+40),q,beta,alpha
B0,C0,q0,beta0,_=raw(0.)
pivots=dict(fixed=(0.,0.),handle=A,arm=D0,link=B0)
def state(t):
 B,C,q,beta,alpha=raw(t)
 u=q-q0;dx,dz=rotate((reach,-drop),u)
 return B,C,u,beta-beta0,(dx,dz+40)
def drive(time_s):
 # 0..3 s open, 3..6 s close.
 return limit*(1-cos(pi*time_s/3))/2
def pose(group,deg):
 B,C,u,v,F=state(radians(deg))
 return {'fixed':((0.,0.),0.),'handle':(A,radians(deg)),'link':(B,v),'arm':(D0,u)}[group]
def transform(t,group,deg,qref=(0,0,0,1)):
 assert list(qref)==[0,0,0,1]
 (x,z),w=pose(group,deg)
 h,k=pivots[group]
 X,Z=rotate((t[0]-h,t[2]-k),w)
 return [x+X,t[1],z+Z],[0,-sin(w/2),0,cos(w/2)]
