"""HD48 straight bevels. Ruled, sampled Tredgold flank strips. Local positive Z is away from the pitch apex."""
import cadquery as cq
from math import pi,sin,cos,sqrt,acos,tan,atan2,hypot,radians,degrees
Ro=hypot(48,16);fraction=1-10/Ro
pressure=radians(20);ha=1.7;hf=2.25;thin=.18
def radial(profile):
 return cq.Workplane("XZ").polyline(profile).close().revolve(360,(0,0),(0,1)).val()
def outline(n,u):
 R=n;h=16 if n==48 else 48
 delta=atan2(R,h)
 rv=R/cos(delta);rb=rv*cos(pressure)
 t=acos(min(1,rb/(rv+u)))
 psi=(pi/2-thin/2)/R+((tan(pressure)-pressure)-(tan(t)-t))/cos(delta)
 return R+u*cos(delta),h-u*sin(delta),psi
def tooth(n):
 rings=[]
 for u in [-2.65,-2.02,-1.55,-1,-.5,0,.55,1.1,ha]:
  r,h,s=outline(n,u)
  pts=[cq.Vector(k*r*cos(s),sign*k*r*sin(s),k*h) for k,sign in [(fraction,-1),(1,-1),(1,1),(fraction,1)]]
  rings.append(cq.Wire.makePolygon(pts,close=True))
 return cq.Solid.makeLoft(rings,ruled=True)
def make(n):
 r,h,_=outline(n,-hf);lower=fraction*h;rt=r*fraction
 if n==48:
  path=[(6,10.2),(11,10.2),(11,19),(36,19),(36,lower),(rt,lower),(r,h),(r,23.4),(46.7,24),(36,24),(36,23),(11,23),(11,24),(8,24),(8,32.7),(6,32.7)]
  blank=radial(path).cut(cq.Solid.makeBox(24,24,10,(-12,-30,24)))
  for a in range(0,360,60):blank=blank.cut(cq.Solid.makeCylinder(10,7,(23.5,0,18)).rotate((0,0,0),(0,0,1),a+30))
 else:
  path=[(5,lower),(rt,lower),(r,h),(12.4,h),(12.4,53),(11.4,54),(5,54)]
  blank=radial(path)
 sample=tooth(n)
 teeth=[sample.rotate((0,0,0),(0,0,1),(i+(.5 if n==16 else 0))*360/n) for i in range(n)]
 g=blank.fuse(*teeth).clean()
 assert len(g.Solids())==1 and g.isValid()
 return g.Solids()[0].rotate((0,0,0),(1,0,0),90 if n==48 else 180)
