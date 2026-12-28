"""SC50 inline slider-crank. Positive Y shaft, vertical Z bore, mm. CadQuery 2.7."""
import cadquery as cq
from math import pi,sin,cos,radians
from pathlib import Path
import json
MACHINE='machine_004_piston_crank'
R=20.;L=80.;H=R+L
posts=[(x,y) for y in [-19,19] for x in [-46,46]]
def Y(y0,y1,d,x=0,z=0):return cq.Solid.makeCylinder(d/2,y1-y0,(x,y0,z),(0,1,0))
def Z(z0,z1,d,x=0,y=0):return cq.Solid.makeCylinder(d/2,z1-z0,(x,y,z0))
def box(x,X,y,Y,z,Z):return cq.Solid.makeBox(X-x,Y-y,Z-z,(x,y,z))
def plate(z,w,b,t,r):return cq.Workplane('XY',origin=(0,0,z)).rect(w,b).extrude(t).edges('|Z').fillet(r).val()
def yr(y0,y1,d,b):return Y(y0,y1,d).cut(Y(y0-1,y1+1,b))
def zr(z0,z1,d,b):return Z(z0,z1,d).cut(Z(z0-1,z1+1,b))
def hexZ(z,t,w):return cq.Workplane('XY',origin=(0,0,z)).polygon(6,w/cos(pi/6)).extrude(t).val()
def hexY(y,t,w):return hexZ(y,t,w).rotate((0,0,0),(1,0,0),-90)
def rot(s,theta):return s.rotate((0,0,0),(0,1,0),theta)
def barrel():
 b=plate(40,112,68,10,9).fuse(Z(50,128,60))
 for z in [55,65,75,85,95,105,115,125]:b=b.fuse(Z(z,z+3,69))
 for x,y in posts:b=b.cut(Z(39,51,6.6,x,y))
 return b.cut(Z(39,130,50)).clean()
def piston():
 p=Z(-16,22,49.84).cut(Z(-18,11,42))
 p=p.fuse(Y(-21.7,-7,19),Y(7,21.7,19)).cut(Y(-27,27,10.06))
 p=p.cut(Y(-23.45,-22.35,11.5),Y(22.35,23.45,11.5))
 p=p.cut(zr(12,14.12,54,46.4),zr(17,18.62,54,46.4))
 return p.clean()
def defs():
 one=[(0,0,0)]
 frame=plate(-62,122,124,17,10).translate((0,10,0))
 frame=frame.fuse(box(-25,25,21,43,-45,0),Y(21,43,50)).cut(Y(20,44,24))
 for x,y in posts:frame=frame.cut(Z(-63,-44,6.6,x,y),Z(-63,-55,11.5,x,y))
 for x in (-49,49):
  for y in (-40,60):frame=frame.cut(Z(-63,-44,9,x,y))
 yield 'bearing_frame',frame.clean(),one,'34495D','fixed'
 stand=Z(-45,40,14).cut(Z(-46,-32,6),Z(27,41,6))
 yield 'support_column',stand,[(x,y,0) for x,y in posts],'849AAB','fixed'
 yield 'finned_cylinder',barrel(),one,'107C83','fixed'
 yield 'main_bushing',Y(19,21,30).fuse(Y(21,43,24)).cut(Y(18,44,16.08)).clean(),one,'C18A50','fixed'
 shaft=Y(7,18.8,68).fuse(Y(18.8,61,16)).cut(Y(6,17.5,8,0,R),Y(42.5,62,6),box(-10,10,43.1,63,-10,-6))
 for a in [-60,60]:shaft=shaft.cut(rot(Y(6,20,13,0,22),a))
 yield 'crankshaft',shaft.clean(),one,'48788E','crank'
 hub=Y(43.25,61.2,27).fuse(Y(49,55,66),yr(46,58,76,62))
 hub=hub.cut(Y(42,63,16.10).cut(box(-11,11,41,64,-11,-6.06)))
 for a in range(0,360,60):hub=hub.cut(rot(Y(48,56,12,0,22),a))
 yield 'flywheel',hub.clean(),one,'425F76','crank'
 web=cq.Workplane('XZ',origin=(0,4,0)).polyline([(-8,0),(8,0),(6,L),(-6,L)]).close().extrude(8).val()
 rod=web.fuse(Y(-6,6,24),Y(-6,6,19,0,L))
 window=box(-2.5,2.5,-5,5,19,62).fuse(Y(-5,5,5,0,19),Y(-5,5,5,0,62))
 rod=rod.cut(Y(-8,8,16),Y(-8,8,14,0,L),window)
 yield 'connecting_rod',rod.clean(),[(0,0,R)],'DC812C','rod'
 cp=Y(-11.5,-6.5,19).fuse(Y(-6.5,7,12),Y(7,17,8)).cut(hexY(-12,4.5,6))
 yield 'crankpin',cp.clean(),[(0,0,R)],'A5B4BD','crank'
 yield 'big_end_bush',yr(-6,6,16,12.06),[(0,0,R)],'CA904B','rod'
 yield 'small_end_bush',yr(-6,6,14,10.06),[(0,0,H)],'CA904B','rod'
 yield 'piston',piston(),[(0,0,H)],'D2DCE2','slider'
 yield 'wrist_pin',yr(-22.2,22.2,10,6),[(0,0,H)],'879BAA','slider'
 clip=yr(-.5,.5,11.38,8.4).cut(box(0,8,-1,1,-.85,.85))
 yield 'pin_clip',clip,[(0,-22.9,H),(0,22.9,H)],'384F62','slider'
 yield 'upper_ring',zr(0,1.5,49.94,46.5).cut(box(0,27,-.3,.3,-1,2)),[(0,0,H+17.06)],'485866','slider'
 yield 'lower_ring',zr(0,2,49.94,46.5).cut(box(-27,0,-.3,.3,-1,3)),[(0,0,H+12.06)],'627480','slider'
 screw=Z(-20,0,6).fuse(Z(0,6,10)).cut(hexZ(2.5,4,5)).clean()
 yield 'column_screw',screw,[(x,y,50) for x,y in posts]+[(x,y,-55) for x,y in posts],'BAC7D1','fixed'
 cap=Y(45.2,61.2,6).fuse(Y(61.2,64.2,22),Y(64.2,68.2,12)).cut(hexY(63.9,6,5))
 yield 'flywheel_retainer',cap.clean(),one,'B3BFC7','crank'
def exploded(i,k):
 # Service board in the XZ plane, in mm.
 x,y,z={1:(-107,0,-82),2:(-198+(k-1)*28,0,18),3:(-114,0,144),4:(-60,0,34),5:(-1,0,44),
 6:(87,0,45),7:(5,0,166),8:(48,0,133),9:(48,0,166),10:(48,0,198),
 11:(117,0,157),12:(182,0,156),13:(159+31*(k-1),0,205),14:(109,0,220),15:(111,0,102),
 16:(-12+(k-1)*27,0,-92),17:(173,0,36)}[i]
 return [x,y,z]
def build(root):
 root=Path(root);m=root/'machines'/MACHINE;pl=m/'parts_in_place';pl.mkdir(exist_ok=True,parents=True)
 asm=cq.Assembly(name=MACHINE);rows=[]
 for i,(slug,shape,locs,color,group) in enumerate(defs(),1):
  ref=f'p{i:02d}_{slug}'
  assert shape.isValid() and len(shape.Solids())==1,ref
  s=shape.Solids()[0];center=s.BoundingBox().center
  print(ref,round(s.Volume(),3),center,flush=True)
  base=root/'parts_library'/ref;base.mkdir(exist_ok=True,parents=True)
  s.translate(center.multiply(-1)).exportStep(str(base/'model.step'))
  if i==3:
   # Display only. Retain the complete lower flange and remove the front half of the upper wall.
   cut=s.cut(box(-40,40,-42,0,50,130)).clean()
   assert cut.isValid() and len(cut.Solids())==1
   cut.translate(center.multiply(-1)).exportStep(str(m/'section_display.step'))
  for k,vec in enumerate(locs,1):
   name=f'{ref}_{k:02d}';flip=i==16 and k>4
   a=(s.rotate((0,0,0),(1,0,0),180) if flip else s).translate(vec)
   a.exportStep(str(pl/(name+'.step')))
   asm.add(a,name=name,color=cq.Color(*[int(color[j:j+2],16)/255 for j in (0,2,4)]))
   t=a.BoundingBox().center.toTuple()
   rows.append(dict(part_number=i,part_ref=ref,copy=k,instance_id=name,mask_id=len(rows)+1,finish=color,
    translation_mm=[round(x,9) for x in t],rotation_xyzw=[1,0,0,0] if flip else [0,0,0,1],
    exploded_translation_mm=exploded(i,k),motion_group=group,in_place_step='parts_in_place/'+name+'.step'))
 assert len(rows)==28
 asm.export(str(m/'assembly_full.step'))
 (m/'placements.json').write_text(json.dumps(rows,indent=2)+'\n')
if __name__=='__main__':build('SC50')
