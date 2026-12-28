"""EGP20 nominal CAD generator. Run in a new working directory with CadQuery 2.7.
All dimensions are millimetres. Rotors have integrated shafts and right-handed XYZ axes.
"""
import cadquery as cq
from math import pi,sin,cos,tan,sqrt,asin,radians,hypot
from pathlib import Path
import json
N=20
MODULE=2.
ANGLE=radians(20)
PITCH=N*MODULE/2
BASE=PITCH*cos(ANGLE)
TIP=PITCH+MODULE
ROOT=PITCH-1.25*MODULE
THIN=.05
Z0=11.04
BOLTS=[(-48,-31),(0,-33),(48,-31),(48,31),(0,33),(-48,31)]
def Z(x,y,z,h,d):return cq.Solid.makeCylinder(d/2,h,(x,y,z))
def Y(a,b,d):return cq.Solid.makeCylinder(d/2,b-a,(0,a,0),(0,1,0))
def box(x,X,y,Y,z,Z):return cq.Solid.makeBox(X-x,Y-y,Z-z,(x,y,z))
def rr(w,h,r,z,t):
 return cq.Workplane('XY',origin=(0,0,z)).rect(w,h).extrude(t).edges('|Z').fillet(r).val()
def ring(z,t,od,id_,x=0):return Z(x,0,z,t,od).cut(Z(x,0,z-1,t+2,id_))
def eight(r,z,t):return Z(-20,0,z,t,2*r).fuse(Z(20,0,z,t,2*r)).clean()
def polar(r,a):return cq.Vector(r*cos(a),r*sin(a),-8.)
def gear(x,phase):
 # Spline samples on the involute. Tangent root rounds and a radial segment below the base circle.
 edges=[];step=2*pi/N
 h=pi/(2*N)-THIN/(2*PITCH)+tan(ANGLE)-ANGLE
 tmax=sqrt((TIP/BASE)**2-1)
 fil=.55;da=asin(fil/(ROOT+fil));rt=sqrt((ROOT+fil)**2-fil**2)
 def arc(a,b,c):return cq.Edge.makeThreePointArc(a,b,c)
 def circ(r,a,b):return arc(polar(r,a),polar(r,(a+b)/2),polar(r,b))
 def flank(q,s):
  from math import atan
  return [polar(BASE*sqrt(1+t*t),q+s*(h-t+atan(t))) for t in [tmax*i/24 for i in range(25)]]
 def rootarc(q,s):
  a=q+s*(h+da);c=polar(ROOT+fil,a);u=polar(ROOT,a);v=polar(rt,q+s*h)
  mid=c+((u-c)+(v-c)).normalized()*fil
  return arc(u,mid,v) if s<0 else arc(v,mid,u)
 for j in range(N):
  q=phase+j*step;lo=flank(q,-1);hi=flank(q,1)
  edges.extend([rootarc(q,-1),cq.Edge.makeLine(polar(rt,q-h),lo[0]),cq.Edge.makeSpline(lo),
    arc(lo[-1],polar(TIP,q),hi[-1]),cq.Edge.makeSpline(hi[::-1]),cq.Edge.makeLine(hi[0],polar(rt,q+h)),rootarc(q,1),
    circ(ROOT,q+h+da,q+step-h-da)])
 outline=cq.Wire.assembleEdges(edges)
 gear=cq.Solid.extrudeLinear(outline,[],(0,0,16))
 return gear.translate((x,0,0))
def seal(z,t):return rr(95,55,10,z,t).cut(rr(91,51,8,z-1,t+2))
def cover(front):
 z=Z0 if front else -Z0-18
 p=rr(116,80,12,z,18)
 if front:
  p=p.fuse(box(-65,65,-12,12,z,z+18),Z(-65,0,z,18,24),Z(65,0,z,18,24),Z(-20,0,z+18,6,34)).clean()
  p=p.cut(Z(-65,0,z-1,20,10.5),Z(65,0,z-1,20,10.5),Z(-20,0,z-1,26,17),Z(-20,0,z+18,8,26))
 for x in [-20,20]:p=p.cut(Z(x,0,Z0-1 if front else -Z0-12,13,22))
 for x in [-51,51]:p=p.cut(Z(x,0,Z0-1 if front else -Z0-5.5,6.5,5))
 for x,y in BOLTS:p=p.cut(Z(x,y,z-1 if front else -Z0-12,20 if front else 13,6.6 if front else 6))
 return p.clean()
def define():
 p=rr(116,80,12,-Z0,2*Z0).fuse(Y(-48,-39,18),Y(39,48,18))
 p=p.cut(eight(22.08,-15,30),Y(-50,-7,10),Y(7,50,12),Y(-50,-40,12),Y(40,50,14))
 for x,y in BOLTS:p=p.cut(Z(x,y,-14,28,6.6))
 for x in [-51,51]:p=p.cut(Z(x,0,-14,28,5))
 p=p.cut(seal(-Z0-1,2),seal(Z0-1,2)).clean()
 yield 'port_housing',p,[(0,0,0)],'146979'
 yield 'front_flange',cover(True),[(0,0,0)],'294863'
 yield 'rear_cover',cover(False),[(0,0,0)],'294863'
 drive=gear(-20,0).fuse(Z(-20,0,-22.75,78.75,16)).cut(box(-23,-17,-12,-5,37,55))
 yield 'drive_rotor',drive,[(0,0,0)],'D09B47'
 idle=gear(20,pi/N).fuse(Z(20,0,-22.75,45.5,16))
 yield 'idler_rotor',idle,[(0,0,0)],'9CAFC1'
 plate=eight(22.03,-1.5,3).cut(Z(-20,0,-2,4,16.3),Z(20,0,-2,4,16.3),box(-3.5,3.5,2.8,24,-2,2),box(-3.5,3.5,-24,-2.8,-2,2)).clean()
 yield 'wear_plate',plate,[(0,0,9.54),(0,0,-9.54)],'B78856'
 yield 'journal_bushing',ring(-6,12,22,16.04),[(x,0,z) for z in [17.04,-17.04] for x in [-20,20]],'C59156'
 yield 'face_seal',seal(-.5,1),[(0,0,10.54),(0,0,-10.54)],'293340'
 # Installed annular seal envelope with a recessed face, omitting internal construction.
 oil=ring(-3,6,26,16).cut(ring(1.8,2,23,19))
 yield 'shaft_seal',oil,[(-20,0,32.04)],'202B39'
 bolt=Z(0,0,-50,50,6).fuse(Z(0,0,0,6,10))
 keyhole=cq.Workplane('XY',origin=(0,0,2.5)).polygon(6,5/cos(pi/6)).extrude(4).val()
 yield 'cover_screw',bolt.cut(keyhole),[(x,y,29.04) for x,y in BOLTS],'91A1B1'
 yield 'locating_pin',Z(0,0,-16,32,5),[(x,0,0) for x in [-51,51]],'A3B4C1'
 yield 'parallel_key',box(-3,3,-3,3,-9,9),[(-20,-8,46)],'BCC8D4'
def build(root):
 root=Path(root);machine=root/'machines'/'machine_002_external_gear_pump'
 placed=machine/'parts_in_place';placed.mkdir(exist_ok=True,parents=True)
 asm=cq.Assembly(name='machine_002_external_gear_pump');records=[]
 for i,(n,s,locs,color) in enumerate(define(),1):
  ref=f'p{i:02d}_{n}'
  assert s.isValid() and len(s.Solids())==1,ref
  s=s.Solids()[0]
  bb=s.BoundingBox();c=bb.center
  centered=s.translate(c.multiply(-1))
  print(ref,len(s.Faces()),round(s.Volume(),3),flush=True)
  folder=root/'parts_library'/ref;folder.mkdir(exist_ok=True,parents=True)
  centered.exportStep(str(folder/'model.step'))
  for k,a in enumerate(locs,1):
   uid=f'{ref}_{k:02d}';shape=s.translate(a)
   shape.exportStep(str(placed/(uid+'.step')))
   asm.add(shape,name=uid,color=cq.Color(*[int(color[j:j+2],16)/255 for j in (0,2,4)]))
   records.append(dict(part_ref=ref,part_number=i,copy=k,instance_id=uid,mask_id=len(records)+1,translation_mm=[round(j+l,7) for j,l in zip(c.toTuple(),a)],rotation_xyzw=[0,0,0,1],finish=color))
 asm.export(str(machine/'assembly_full.step'))
 (machine/'placements.json').write_text(json.dumps(records,indent=2))
if __name__=='__main__':build('EGP20')
