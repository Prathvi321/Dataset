"""HD48 nominal CAD, mm. Run in an empty directory. Free threads represented by nominal cylinders."""
import cadquery as cq
from pathlib import Path
import json,math,sys
import bevel
from bevel import radial as rev
def box(x,X,y,Y,z,Z):return cq.Solid.makeBox(X-x,Y-y,Z-z,(x,y,z))
def Z(z,Z,d,x=0,y=0):return cq.Solid.makeCylinder(d/2,Z-z,(x,y,z))
def Y(y,t,d,x=0,z=0):return cq.Solid.makeCylinder(d/2,t-y,(x,y,z),(0,1,0))
def ring(low,high,od,bore):return Z(low,high,od).cut(Z(low-1,high+1,bore))
def turn(s,w):return s.rotate((0,0,0),(1,0,0),w)
def down(p):return turn(rev(p),180)
def hexz(z,l,af):return cq.Workplane('XY',origin=(0,0,z)).polygon(6,af/math.cos(math.pi/6)).extrude(l).val()
def twist():
 # Two concave channels on the same twisted section. A conical envelope clips the tip.
 a=math.sqrt(2)
 path=cq.Workplane('XY',origin=(0,0,-170)).moveTo(a,-a).threePointArc((.6,0),(a,a)).threePointArc((0,2),(-a,a)).threePointArc((-.6,0),(-a,-a)).threePointArc((0,-2),(a,-a)).close()
 fl=path.twistExtrude(38,570).val()
 h=2/math.tan(math.radians(59))
 cone=cq.Solid.makeCone(0,5,2.5*h,(0,0,-169))
 fl=fl.intersect(cone.fuse(Z(-166.5,-131,9)))
 return fl.fuse(Z(-132,-101,4)).clean()
def parts():
 one=[(0,0,0)]
 # The three bearing bores are distinct from the handle socket.
 f=cq.Workplane('XY',origin=(0,27.5,-72)).rect(18,13).extrude(136).edges('|Z').fillet(3).val()
 for lo,hi,d in [(-72,-57,22),(-35,-20,22),(50,64,24)]:
  f=f.fuse(Z(lo,hi,d),box(-9,9,0,27.5,lo,hi))
 f=f.fuse(Y(-10,34,22)).cut(Y(-11,35,8),Z(-73,-56,14),Z(-36,-19,14),Z(53,66,12)).clean()
 yield 'frame',f,one,'15565E','ground'
 wood=rev([(0,54),(6,54),(6,64),(8,64),(8,73),(13,73),(13.4,75),(13.4,77),(12,78),(12,81),(14,86),(17.5,98),(19.5,114),(20,130),(19,144),(17,154),(15,160),(12,164),(7,167),(0,168)])
 yield 'palm_handle',wood,one,'9E4823','ground'
 yield 'ferrule',rev([(8,64),(11.4,64),(12.5,65),(12.5,66),(12,66.5),(12,70.5),(12.5,71),(12.5,72),(12,73),(8,73)]),one,'DBA351','ground'
 brace=turn(rev([(0,28),(2.5,28),(2.5,37),(9,37),(11,39),(11,43),(10,44),(10,49),(12,55),(14.5,67),(16,79),(16,92),(15,98),(12,103),(8,106),(0,107)]),-90)
 yield 'side_handle',brace,one,'A34E27','ground'
 axle=Y(-33,34,8).fuse(Y(34,37,16)).cut(Y(-34,-24,5),Y(27,38,5)).clean()
 yield 'wheel_axle',axle,one,'8399A5','ground'
 yield 'wheel_bush',Y(-32.7,-10.2,12).cut(Y(-33,-10,8.08)),one,'BD8947','wheel'
 yield 'bevel_wheel',bevel.make(48),one,'B83229','wheel'
 plate=box(0,62,-32.4,-24.2,-7,7).fuse(Y(-32.4,-24.2,12*2),Y(-32.4,-24.2,18,62))
 d=Y(-33,-24,16.14).cut(box(-20,20,-40,-20,-15,-6.08))
 plate=plate.cut(d,Y(-33,-24,6,62))
 for x in (22,35,48):plate=plate.cut(Y(-33,-24,7,x))
 yield 'crank_arm',plate.clean(),one,'BDC7CD','wheel'
 cap=Y(-37,-33,20).fuse(Y(-33,-25,5)).cut(turn(hexz(34.5,4,5),90)).clean()
 yield 'axle_cap',cap,one,'D29E4C','ground'
 stud=Y(-97.8,-93.8,13).fuse(Y(-93.8,-37,8),Y(-37,-32.4,12),Y(-32.4,-25.4,6)).cut(turn(hexz(95.3,4,4),90)).clean()
 yield 'crank_stud',stud,[(62,0,0)],'ABBCCC','wheel'
 knob=turn(rev([(4.06,37.25),(8,37.25),(10,39),(10,42),(9,44),(9.2,48),(11.5,56),(13,66),(13,78),(12,85),(10,90),(7,93.55),(4.06,93.55)]),90)
 knob=knob.cut(box(12,16,-90,-50,-6,6)).clean()
 yield 'crank_grip',knob,[(62,0,0)],'A04C25','grip'
 spindle=Z(-72.25,-19.75,10).fuse(Z(-79,-72.25,16),Z(-91,-79,10)).cut(Z(-28.75,-18,5)).clean()
 yield 'spindle',spindle,one,'9DAFBB','output'
 yield 'spindle_bush',ring(-7.5,7.5,14,10.08),[(0,0,-27.5),(0,0,-64.5)],'D19B50','ground'
 yield 'pinion',bevel.make(16),one,'C6964B','output'
 cap=Z(-19.75,-15.75,16).fuse(Z(-27.75,-19.75,5)).cut(hexz(-18.25,4,4)).clean()
 yield 'spindle_cap',cap,one,'91A6B2','output'
 body=down([(0,79),(8.6,79),(10.8,81.2),(10.8,84),(10.2,84.6),(10.2,85.4),(10.8,86),(10.8,91),(10,92),(8,92),(8,107),(0,107)]).cut(Z(-92,-78,10),Z(-108,-99,4.3))
 yield 'chuck_body',body,one,'AEBBC2','output'
 col=down([(2,107),(7,107),(7,111),(5,119),(2,119)])
 for j in range(4):col=col.cut(box(0,9,-.35,.35,-120,-108.5).rotate((0,0,0),(0,0,1),90*j))
 yield 'split_collet',col.clean(),one,'C1CCD2','output'
 nut=down([(8,94),(12,94),(13.5,95.5),(13.5,110.5),(12,112),(11.5,112),(11.5,114),(8.5,121),(4,121),(4,119),(5,119),(7,111),(7.3,111),(7.3,107),(8,107)])
 cuts=[Z(-113,-93,2.7,14.25).rotate((0,0,0),(0,0,1),360*i/24) for i in range(24)]
 yield 'chuck_sleeve',nut.cut(*cuts).clean(),one,'263B49','output'
 yield 'twist_bit',twist(),one,'8295A2','output'
def generate(target):
 d=Path(target);m=d/'machines'/'machine_006_hand_drill';m.mkdir(exist_ok=True,parents=True)
 ass=cq.Assembly(name='HD48');rows=[]
 for i,(name,body,locations,color,group) in enumerate(parts(),1):
  k=f'p{i:02d}_{name}';print(k,body.Volume(),len(body.Solids()),body.isValid(),flush=True)
  assert body.isValid() and len(body.Solids())==1
  s=body.Solids()[0];mid=s.BoundingBox().center
  lib=d/'parts_library'/k;lib.mkdir(parents=True,exist_ok=True)
  s.translate(mid.multiply(-1)).exportStep(str(lib/'model.step'))
  for j,offset in enumerate(locations,1):
   obj=s.translate(offset);iid=f'{k}_{j:02d}'
   ass.add(obj,name=iid,color=cq.Color(*[int(color[v:v+2],16)/255 for v in (0,2,4)]))
   rows.append(dict(instance_id=iid,mask_id=len(rows)+1,part_ref=k,motion_group=group,translation_mm=[round(x,8) for x in obj.BoundingBox().center.toTuple()]))
 assert len(rows)==20
 ass.export(str(m/'assembly_full.step'))
 (m/'instances.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
if __name__=='__main__':
 if Path('HD48').exists():raise FileExistsError('Run in an empty directory')
 generate('HD48')
