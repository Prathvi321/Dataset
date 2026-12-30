"""RW24. Seconds, millimetres and degrees. One positive drive and return in two seconds."""
from math import sin,cos,pi,radians,floor
from functools import lru_cache
from tooth_form import outline
def lift_min(delta):
 # In the head frame only the tooth at -15 degrees and its neighbours can touch.
 # Maximise wheel X minus pawl nose X on two linear strips, using clipped edge endpoints.
 if abs(delta%15)<1e-10:return 0.
 b=radians(delta%15);s,c=sin(b),cos(b);best=0.
 pts=[(x*c-y*s,x*s+y*c) for x,y in outline[-15:]+outline[:5]]
 for (x,y),(u,v) in zip(pts,pts[1:]):
  if max(y,v)<-3.1 or min(y,v)>0 or max(x,u)<17.8:continue
  for a,h,slope in [(-3.1,-.6,-3.8/2.5),(-.6,0,0)]:
   if abs(v-y)<1e-12:
    if not a<=y<=h:continue
    l,r=0.,1.
   else:
    l,r=sorted(((a-y)/(v-y),(h-y)/(v-y)))
    l=max(l,0.);r=min(r,1.)
    if l>r:continue
   for t in [l,r]:best=max(best,x+(u-x)*t-17.8-slope*(y+(v-y)*t+.6))
 return best
def ease(u):return .5-.5*cos(pi*max(0,min(1,u)))
@lru_cache(8192)
def state(seconds):
 k=floor(seconds/2);t=seconds-2*k
 if t<.8:
  h=15*ease(t/.8);o=15*k+h;s=0.;phase='drive'
 elif t<1.6:
  d=15.8*ease((t-.8)/.8);h=15-d;o=15*(k+1)
  g=lift_min(d+.04) if d<13.16 else 2.7
  s=g+.01*ease(g/.03)
  phase='return'
 elif t<1.8:
  h=-.8;o=15*(k+1);s=2.71*(1-ease((t-1.6)/.2));phase='reseat'
 else:
  h=-.8*(1-ease((t-1.8)/.2));o=15*(k+1);s=0.;phase='takeup'
 return dict(head_deg=h,output_deg=o,lift_mm=s,phase=phase)
def local(t,g,time_s):
 row=state(time_s);u=row['lift_mm'];x,y,z=t
 if g=='pawl':x+=u
 if g=='spring':x+=u/2
 return [x,y,z],([1-u/17,1.,1.] if g=='spring' else [1.,1.,1.])
def transform(t,g,time_s):
 row=state(time_s);a=radians(row['output_deg'] if g=='rotor' else row['head_deg'])
 (x,y,z),scale=local(t,g,time_s)
 return [x*cos(a)-y*sin(a),y*cos(a)+x*sin(a),z],[0,0,sin(a/2),cos(a/2)],scale
