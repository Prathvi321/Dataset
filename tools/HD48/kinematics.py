"""Angle in degrees. Right-handed CAD coordinates. Input is +Y, output is -Z. Grip rolls freely."""
from math import radians,cos,sin
def transform(t,g,deg):
 a=radians(deg);x,y,z=t
 if g=='wheel':return [x*cos(a)+z*sin(a),y,z*cos(a)-x*sin(a)],[0,sin(a/2),0,cos(a/2)]
 if g=='output':
  b=-3*a
  return [x*cos(b)-y*sin(b),x*sin(b)+y*cos(b),z],[0,0,sin(b/2),cos(b/2)]
 if g=='grip':return [x+62*(cos(a)-1),y,z-62*sin(a)],[0,0,0,1]
 assert g=='ground'
 return list(t),[0,0,0,1]
