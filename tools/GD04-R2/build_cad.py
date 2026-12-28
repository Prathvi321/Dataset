"""GD04 revision 2. Run from a new directory with CadQuery 2.7. Lengths in mm."""
from pathlib import Path
from math import sin,cos,radians,sqrt,pi
import cadquery as cq
import json
R=40.
C=R*sqrt(2)
W=8.24
LOCK=24.
RELIEF=42.25
STAR=sqrt(R**2+(W/2)**2)
MACHINE='machine_003_geneva_drive'
mounts=[(C/2+dx,dy) for dy in (-43,43) for dx in (-70,70)]
def cyl(x,y,z,t,d):return cq.Solid.makeCylinder(d/2,t,(x,y,z))
def block(x,X,y,Y,z,Z):return cq.Solid.makeBox(X-x,Y-y,Z-z,(x,y,z))
def ring(z,t,d,b):return cyl(0,0,z,t,d).cut(cyl(0,0,z-1,t+2,b))
def Dcut(z,t):
 return cyl(0,0,z,t,10.10).cut(block(-10,10,-10,-4.06,z-1,z+t+1))
def socket(x,y,z,t,w):
 return cq.Workplane('XY',origin=(x,y,z)).polygon(6,w/cos(pi/6)).extrude(t).val()
def spin(s,deg):return s.rotate((0,0,0),(0,0,1),deg)
def rnd(x,y,z,w,b,t,r):
 return cq.Workplane('XY',origin=(x,y,z)).rect(w,b).extrude(t).edges('|Z').fillet(r).val()
def cap(z,d,L,h,hd,w):
 return cyl(0,0,z-L,L,d).fuse(cyl(0,0,z,h,hd)).cut(socket(0,0,z+h*.45,h,w)).clean()
def shaft(end):
 s=cyl(0,0,-2.1,2,14).fuse(cyl(0,0,-.1,end+.1,10))
 return s.cut(block(-8,8,-9,-4,14.25,end+1),cyl(0,0,end-13,14,5))
def parts():
 # Shapes are designed about their own functional axes. Copies translate into the machine.
 one=[(0,0,0)];two=[(0,0,0),(C,0,0)]
 s=rnd(C/2,0,0,164,108,12,10)
 for x,y in mounts:s=s.fuse(cyl(x,y,-6,6,18))
 for x,y in mounts:s=s.cut(cyl(x,y,-7,20,6.6))
 for x,y,_ in two:s=s.cut(cyl(x,0,-1,15,16))
 yield 'base_plate',s.clean(),one,'354D65'
 yield 'flanged_bushing',ring(0,12,16,10.08).fuse(ring(12,2,22,10.08)).clean(),two,'D6A26B'
 yield 'input_shaft',shaft(47.45),one,'ABBBC7'
 yield 'output_shaft',shaft(41.45),[(C,0,0)],'ABBBC7'
 sector=cyl(0,0,25,10.6,2*LOCK).cut(cyl(C,0,24,13,2*RELIEF))
 disk=cyl(0,0,15,10,96).fuse(sector).cut(Dcut(14,23),cyl(R,0,14,12,6))
 # Three blind balance-style pockets for phase recognition, no dynamic balancing claimed.
 for angle in (90,180,270):
  disk=disk.cut(cyl(36*cos(radians(angle)),36*sin(radians(angle)),21,6,12))
 yield 'drive_crank',disk.clean(),one,'087F88'
 post=cyl(0,0,15.5,9.5,6).fuse(cyl(0,0,25,11.4,8)).cut(socket(0,0,33.9,4,4))
 yield 'index_pin',post,[(R,0,0)],'D9E1E5'
 wheel=cyl(0,0,25.6,10,2*STAR)
 for i in range(4):
  slot=cyl(15.25,0,24,13,W).fuse(block(15.25,48,-W/2,W/2,24,37))
  wheel=wheel.cut(spin(slot,i*90),spin(cyl(R,R,24,13,2*(LOCK+.35)),i*90))
 wheel=wheel.cut(Dcut(24,14),cyl(17,17,33.8,3,4))
 yield 'geneva_wheel',wheel.clean(),[(C,0,0)],'E18A28'
 yield 'upper_collar',ring(35.6,6,18,10.2),two,'566D82'
 arm=rnd(-17,0,41.6,54,20,6,9.5).cut(Dcut(40,10))
 grip=cyl(-34,0,47.6,4,10).fuse(cyl(-34,0,51.6,22,13))
 grip=grip.fuse(cq.Solid.makeCone(6.5,5,1.5,(-34,0,73.6))).cut(ring(55.3,1.1,16,12).translate((-34,0,0)),ring(69,1.1,16,12).translate((-34,0,0)))
 yield 'hand_crank',arm.fuse(grip).clean(),one,'9BAFBD'
 yield 'mount_screw',cap(12,6,25,6,10,5),[(x,y,0) for x,y in mounts],'9AABB8'
 yield 'input_thrust_washer',ring(14,1,16,10.2),one,'CF9854'
 yield 'output_spacer',ring(14,11.6,14,10.2),[(C,0,0)],'BC884A'
 yield 'cap_washer',ring(0,2,16,5.4),[(0,0,47.6),(C,0,41.6)],'8D9FAD'
 yield 'retaining_screw',cap(0,5,12,5,8.5,4),[(0,0,49.6),(C,0,43.6)],'546677'
def layout(i,k):
 # Coordinates of bounding box midpoints in an inspection layout.
 s=k-1
 return {1:[28,0,-60],2:[-58+s*34,0,-10],3:[-96,0,22],4:[151,0,22],
 5:[-24,0,72],6:[-90,0,78],7:[86,0,72],8:[67+s*34,0,129],
 9:[-34,0,166],10:[[-117,-90,144,171][s],0,-56],11:[10,0,-10],12:[49,0,-10],
 13:[67+s*34,0,165],14:[67+s*34,0,206]}[i]
def group(i,k):
 if i in [1,2,10]:return 'fixed'
 if i in [4,7,12] or (i in [8,13,14] and k==2):return 'output'
 return 'input'
def build(root):
 root=Path(root);M=root/'machines'/MACHINE;pl=M/'parts_in_place';pl.mkdir(parents=True,exist_ok=True)
 asm=cq.Assembly(name=MACHINE);rows=[]
 for i,(slug,shape,locs,color) in enumerate(parts(),1):
  ref=f'p{i:02d}_{slug}'
  assert shape.isValid() and len(shape.Solids())==1,ref
  s=shape.Solids()[0];center=s.BoundingBox().center
  print(ref,round(s.Volume(),4),center,flush=True)
  base=root/'parts_library'/ref;base.mkdir(exist_ok=True,parents=True)
  s.translate(center.multiply(-1)).exportStep(str(base/'model.step'))
  for k,vec in enumerate(locs,1):
   name=ref+f'_{k:02d}';a=s.translate(vec)
   a.exportStep(str(pl/(name+'.step')))
   asm.add(a,name=name,color=cq.Color(*[int(color[j:j+2],16)/255 for j in (0,2,4)]))
   rows.append(dict(part_number=i,part_ref=ref,copy=k,instance_id=name,mask_id=len(rows)+1,finish=color,
    translation_mm=[round(x+y,9) for x,y in zip(center.toTuple(),vec)],rotation_xyzw=[0,0,0,1],
    exploded_translation_mm=layout(i,k),motion_group=group(i,k),in_place_step='parts_in_place/'+name+'.step'))
 assert len(rows)==21
 asm.export(str(M/'assembly_full.step'))
 (M/'placements.json').write_text(json.dumps(rows,indent=2)+'\n')
if __name__=='__main__':build('GD04-R2')
