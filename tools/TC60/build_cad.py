"""TC60 vertical over-centre toggle clamp. Centred local STEP parts and world solids, mm."""
import cadquery as cq
from math import cos,pi,hypot
from pathlib import Path
import json
from kinematics import A,B0,C0,D0
MACHINE='machine_005_toggle_clamp'
def Y(y0,y1,d,p=(0,0)):return cq.Solid.makeCylinder(d/2,y1-y0,(p[0],y0,p[1]),(0,1,0))
def Z(z0,z1,d,x=0,y=0):return cq.Solid.makeCylinder(d/2,z1-z0,(x,y,z0))
def box(x,X,y,Y,z,Z):return cq.Solid.makeBox(X-x,Y-y,Z-z,(x,y,z))
def yr(y0,y1,d,b):return Y(y0,y1,d).cut(Y(y0-1,y1+1,b))
def zr(z0,z1,d,b):return Z(z0,z1,d).cut(Z(z0-1,z1+1,b))
def hexZ(z,t,w):return cq.Workplane('XY',origin=(0,0,z)).polygon(6,w/cos(pi/6)).extrude(t).val()
def hexY(y,t,w):return hexZ(y,t,w).rotate((0,0,0),(1,0,0),-90)
def pos(p,y=0):return (p[0],y,p[1])
def bar(p,q,r,y0,y1):
 vx=q[0]-p[0];vz=q[1]-p[1];s=r/hypot(vx,vz);dx=-vz*s;dz=vx*s
 path=[(P[0]+k*dx,P[1]+k*dz) for P,k in [(p,1),(q,1),(q,-1),(p,-1)]]
 flat=cq.Workplane('XZ',origin=(0,y1,0)).polyline(path).close().extrude(y1-y0).val()
 return flat.fuse(Y(y0,y1,2*r,p),Y(y0,y1,2*r,q)).clean()
def bearingpin(h,d,H):
 return Y(-h-3,-h,H).fuse(Y(-h,h,d)).cut(Y(h-8,h+1,4)).clean()
S=(-53,23)
def defs():
 one=[(0,0,0)]
 f=cq.Workplane('XY',origin=(-30,0,0)).rect(84,64).extrude(8).edges('|Z').fillet(7).val()
 for x in (-62,2):
  for y in (-25,25):f=f.cut(Z(-1,10,7,x,y))
 for y in [-19,15]:
  cheek=box(-62,10,y,y+4,8,40).fuse(box(-52,0,y,y+4,39,50),Y(y,y+4,20,(-52,40)),Y(y,y+4,20,D0))
  f=f.fuse(cheek)
 for p in [A,D0,S]:f=f.cut(Y(-20,20,6 if p==S else 8.08,p))
 yield 'clevis_base',f.clean(),one,'2A6473','fixed'
 yield 'pivot_bush',yr(-6,6,12,8.08),[pos(A),pos(D0)],'CD924C',['handle','arm']
 yield 'pivot_spacer',yr(-4.35,4.35,14,8.2),[pos(p,y) for p in (A,D0) for y in (-10.55,10.55)],'899FAF','fixed'
 handle=box(-48,-32,-6,6,19,54).fuse(Y(-6,6,20,A),bar(A,B0,8,-6,6),box(-47,-33,-6,6,50,140))
 handle=handle.cut(Y(-8,8,12,A),Y(-8,8,10,B0)).clean()
 yield 'handle_lever',handle,one,'43586C','handle'
 grip=cq.Workplane('XY',origin=(-40,0,77)).rect(24,22).extrude(71).edges('|Z').fillet(7).edges('not |Z').fillet(3).val()
 grip=grip.fuse(cq.Workplane('XY',origin=(-40,0,76)).rect(28,26).extrude(7).edges('|Z').fillet(7).edges('not |Z').fillet(1.8).val())
 grip=grip.cut(box(-47,-33,-6,6,75,140)).clean()
 yield 'handle_grip',grip,one,'D43D28','handle'
 arm=bar(D0,C0,9,-6,6).fuse(Y(-6,6,20,D0),box(0,60,-6,6,33,47),Z(33,47,20,60))
 arm=arm.cut(Y(-8,8,12,D0),Y(-8,8,10,C0),Z(31,49,8.6,60)).clean()
 yield 'clamp_arm',arm,one,'256E80','arm'
 link=bar(B0,C0,7.5,-2,2).cut(Y(-3,3,6.08,B0),Y(-3,3,6.08,C0)).clean()
 yield 'toggle_link',link,[(0,y,0) for y in (-8.3,8.3)],'DC8E31','link'
 yield 'anchor_pin',bearingpin(19.2,8,13),[pos(A),pos(D0)],'B3C2CD','fixed'
 yield 'knee_pin',bearingpin(10.55,6,11),[pos(B0),pos(C0)],'99AAB9','link'
 screw=Y(-7,0,4).fuse(Y(0,3,11)).cut(hexY(1,3,3)).clean()
 yield 'pin_retainer',screw,[pos(p,h) for p,h in [(A,19.2),(D0,19.2),(B0,10.55),(C0,10.55)]],'5D758A',['fixed','fixed','link','link']
 yield 'link_bush',yr(-6,6,10,6.08),[pos(B0),pos(C0)],'D6A161',['handle','arm']
 stud=Z(17,22,16).fuse(Z(22,62,8),hexZ(62,5,13)).clean()
 yield 'pressure_spindle',stud,[(60,0,0)],'B2C2CC','arm'
 pad=cq.Workplane('XY',origin=(0,0,14)).circle(10).extrude(6).edges('<Z').fillet(1).val().cut(Z(17,21,16)).clean()
 yield 'contact_pad',pad,[(60,0,0)],'263846','arm'
 yield 'adjuster_nut',hexZ(0,6.5,13).cut(Z(-1,8,8)),[(60,0,z) for z in (24.9,48.6)],'98AAB7','arm'
 yield 'spindle_washer',zr(0,1.6,17,8.4),[(60,0,z) for z in (31.4,47)],'C9D4DE','arm'
 yield 'stop_pin',Y(-22,-19,12).fuse(Y(-19,19,6)).clean(),[pos(S)],'9DABBA','fixed'
 yield 'stop_sleeve',yr(-14.8,14.8,10,6),[pos(S)],'BB833C','fixed'
def exploded(i,k):
 return list({1:(-118,0,-56),2:(-167+28*(k-1),0,29),3:(-166+(k-1)*27,0,-3),
 4:(-39,0,81),5:(-105,0,81),6:(54,0,100),7:(49+53*(k-1),0,38),
 8:(-40+(k-1)*34,0,-50),9:(30+(k-1)*31,0,-50),10:(-36+(k-1)*30,0,-84),
 11:(-163+30*(k-1),0,64),12:(144,0,98),13:(145,0,41),14:(131+36*(k-1),0,-6),
 15:(130+36*(k-1),0,-38),16:(143,0,-79),17:(-158,0,110)}[i])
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
  if i==1:
   # Display only. Remove front cheek above the mounting plate.
   cut=s.cut(box(-70,15,-22,-13,8,58)).clean()
   assert cut.isValid() and len(cut.Solids())==1
   cut.translate(center.multiply(-1)).exportStep(str(m/'section_display.step'))
  for k,vec in enumerate(locs,1):
   name=f'{ref}_{k:02d}';flip=False
   a=(s.rotate((0,0,0),(1,0,0),180) if flip else s).translate(vec)
   a.exportStep(str(pl/(name+'.step')))
   asm.add(a,name=name,color=cq.Color(*[int(color[j:j+2],16)/255 for j in (0,2,4)]))
   t=a.BoundingBox().center.toTuple()
   rows.append(dict(part_number=i,part_ref=ref,copy=k,instance_id=name,mask_id=len(rows)+1,finish=color,
    translation_mm=[round(x,9) for x in t],rotation_xyzw=[1,0,0,0] if flip else [0,0,0,1],
    exploded_translation_mm=exploded(i,k),motion_group=group if isinstance(group,str) else group[k-1],in_place_step='parts_in_place/'+name+'.step'))
 assert len(rows)==30
 asm.export(str(m/'assembly_full.step'))
 (m/'placements.json').write_text(json.dumps(rows,indent=2)+'\n')
if __name__=='__main__':build('TC60')
