"""RW24. Run in an empty directory to construct the local STEP library and placements."""
import cadquery as cq, math,json
from pathlib import Path
from tooth_form import outline,nose
from math import cos,sin,radians,pi,sqrt
machine='machine_007_ratchet_wrench_head'
def circle(r,z,h,x=0,y=0):return cq.Solid.makeCylinder(r,h,(x,y,z))
def axial(r,x,L,z=0):return cq.Solid.makeCylinder(r,L,(x,0,z),(1,0,0))
def ring(r,b,h):return circle(r,0,h).cut(circle(b,-1,h+2))
def block(x,X,y,Y,z,Z):return cq.Solid.makeBox(X-x,Y-y,Z-z,(x,y,z))
def poly(xy,z,h):return cq.Workplane('XY',origin=(0,0,z)).polyline(xy).close().extrude(h).val()
def rounded(x,y,w,b,z,h,r):return cq.Workplane('XY',origin=(x,y,z)).rect(w,b).extrude(h).edges('|Z').fillet(r).val()
def square(w,c,z,h):
 t=w/2
 return poly([(t-c,t),(-t+c,t),(-t,t-c),(-t,-t+c),(-t+c,-t),(t-c,-t),(t,-t+c),(t,t-c)],z,h)
def spring(L,dm,d,n):
 # Constant pitch round wire, plain ends, clipped to two seating planes.
 r=dm/2; pitch=(L-.6*d)/n
 path=cq.Wire.makeHelix(pitch,L-.6*d,r)
 plane=cq.Plane(origin=(r,0,0),xDir=(1,0,0),normal=(0,r,pitch/(2*pi)))
 helix=cq.Workplane(plane).circle(d/2).sweep(path,isFrenet=True).val().translate((0,0,.3*d))
 return helix.intersect(block(-5,5,-5,5,0,L)).rotate((0,0,0),(0,1,0),90)
bolts=[(x,y,0) for x,y in [(-17,-17),(-17,17),(17,-17),(17,17),(47,-8.5),(47,8.5)]]
def shapes():
 one=[(0,0,0)]
 main=circle(27.6,-8.2,12.8).fuse(rounded(50,0,100,26,-8.2,12.8,12.9)).clean()
 main=main.cut(circle(21.15,-4.6,11),circle(11,-10,12),block(15,28,-3.2,3.2,-4.6,6),block(26,50,-4.08,4.08,-4.6,6),circle(5,-10,18,88),rounded(69,0,24,12,3.4,3,5.5))
 for x,y,_ in bolts:main=main.cut(circle(1.5,-5.4,12,x,y))
 yield 'housing',main.clean(),one,'head'
 lid=circle(27.6,4.6,3.6).fuse(rounded(27.5,0,55,26,4.6,3.6,6)).clean().cut(circle(11,4,6))
 for x,y,_ in bolts:lid=lid.cut(circle(1.65,4,6,x,y),circle(2.85,6.15,3,x,y))
 for ang in [0,90,180,270]:
  def pt(r,a):return (r*cos(radians(a)),r*sin(radians(a)))
  window=cq.Workplane('XY',origin=(0,0,4)).moveTo(*pt(14,-34)).lineTo(*pt(21.15,-34)).threePointArc(pt(21.15,0),pt(21.15,34)).lineTo(*pt(14,34)).threePointArc(pt(14,0),pt(14,-34)).close().extrude(6).val()
  lid=lid.cut(window.rotate((0,0,0),(0,0,1),ang))
 lid=lid.cut(rounded(34,0,31,4.8,4,6,2.3))
 yield 'inspection_cover',lid.clean(),one,'head'
 yield 'journal_bush',ring(11,9.05,3.6),[(0,0,-8.2),(0,0,4.6)],'head'
 yield 'thrust_washer',ring(13,9.06,.5),[(0,0,-4.6),(0,0,4.1)],'head'
 wheel=poly(outline,-4,8).fuse(circle(9,-8,16)).clean().cut(square(9.62,.15,-10,20),circle(5.65,-1.5,3))
 for i in range(8):
  a=radians(45*i+22.5);wheel=wheel.cut(circle(1.35,-5,10,14.85*cos(a),14.85*sin(a)))
 yield 'ratchet_wheel',wheel.clean(),one,'rotor'
 p=poly(nose,-3.95,7.9).cut(circle(1.05,3.35,1.5,28.9))
 yield 'sliding_pawl',p,one,'pawl'
 yield 'return_spring',spring(17,4.7,.70,8),[(32,0,0)],'spring'
 yield 'spring_seat',block(49,50,-4,4,-4,4),one,'head'
 plug=square(9.5,.55,-20,28).fuse(circle(8,8,1.6)).clean()
 for z in [0,-14.5]:
  plug=plug.cut(axial(1.58,-3,7.5,z),axial(sqrt(1.5**2-.7**2),4.4,2,z))
 arrow=[(-4,-.7),(1,-.7),(1,-2.8),(5,0),(1,2.8),(1,.7),(-4,.7)]
 yield 'drive_insert',plug.cut(poly(arrow,9.15,1)),one,'rotor'
 pair=lambda x:[(x,0,0),(x,0,-14.5)]
 yield 'detent_ball',cq.Solid.makeSphere(1.5,angleDegrees1=-90),pair(3.8),'rotor'
 yield 'detent_pad',axial(1.45,0,.45),pair(1.85),'rotor'
 yield 'detent_spring',spring(4.85,1.9,.29,6),pair(-3),'rotor'
 screw=circle(1.5,-3.85,10).fuse(circle(2.65,6.15,1.95)).clean()
 socket=cq.Workplane('XY',origin=(0,0,6.95)).polygon(6,2/cos(pi/6)).extrude(2).val()
 yield 'cover_screw',screw.cut(socket),bolts,'head'
def layout(i,k):
 return {1:(26,-47,0),2:(3,23,0),3:(-51,45-28*k,0),4:(-80,45-33*k,0),5:(-61,-34,0),6:(53,51,0),7:(83,51,0),8:(106,51,0),9:(82,11,0),10:(111,25-k*10,0),11:(124,25-k*10,0),12:(140,25-k*10,0),13:(122+13*(k%3),-18-16*(k//3),0)}[i]
def build(d):
 m=d/'machines'/machine;m.mkdir(parents=True,exist_ok=True)
 rows=[]
 for i,(n,shape,locations,group) in enumerate(shapes(),1):
  ref='p%02d_'%i+n
  print(ref,len(shape.Solids()),shape.isValid(),round(shape.Volume(),3),flush=True)
  assert shape.isValid() and len(shape.Solids())==1
  s=shape.Solids()[0];ctr=s.BoundingBox().center
  lib=d/'parts_library'/ref;lib.mkdir(exist_ok=True,parents=True)
  s.translate(ctr.multiply(-1)).exportStep(str(lib/'model.step'))
  for j,t in enumerate(locations):
   rows.append(dict(instance_id=ref+'_%02d'%(j+1),mask_id=len(rows)+1,part_ref=ref,motion_group=group,translation_mm=[round(x+y,9) for x,y in zip(t,ctr.toTuple())],exploded_translation_mm=layout(i,j)))
 (m/'instances.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
if __name__=='__main__':
 d=Path('RW24')
 if (d/'parts_library').exists():raise FileExistsError('Use a new directory')
 build(d)
