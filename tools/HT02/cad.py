"""HT02 authored solids. All input coordinates are millimetres, XY is the main work plane."""
from math import *
import cadquery as c
from cadquery import Solid as S, Vector as V, Workplane as W, Wire
import numpy as np
def cyl(x0,x1,r,y=0,z=0):return S.makeCylinder(r,x1-x0,(x0,y,z),(1,0,0))
def disk(x,y,r,t,z=0):return S.makeCylinder(r,t,(x,y,z-t/2))
def turn(pts):
 return W('XY').polyline([(pts[0][0],0)]+pts+[(pts[-1][0],0)]).close().revolve(360,(0,0),(1,0)).val()
def union(*a):
 s=a[0]
 for other in a[1:]:s=s.fuse(other)
 return s.clean()
def poly(pts,t,z=0,r=0):
 w=W('XY',origin=(0,0,z-t/2)).polyline(pts).close().extrude(t)
 return (w.edges('|Z').fillet(r) if r else w).val()
def rect(a,b,l,h,t,z=0,r=0):return poly([(a,l),(b,l),(b,h),(a,h)],t,z,r)
def bar(x1,y1,x2,y2,w,t,z=0):
 L=hypot(x1-x2,y1-y2)
 return W('XY',origin=((x1+x2)/2,(y1+y2)/2,z-t/2)).slot2D(L+w,w,degrees(atan2(y2-y1,x2-x1))).extrude(t).val()
def star(x,y,r,n=6,angle=0):return [(x+r*cos(angle+2*pi*i/n),y+r*sin(angle+2*pi*i/n)) for i in range(n)]
def loft(sec):
 return S.makeLoft([Wire.makePolygon([V(*p) for p in ps],close=True) for ps in sec],True)
def lx(secs):
 return loft([[(x,y-b/2,z-d/2),(x,y+b/2,z-d/2),(x,y+b/2,z+d/2),(x,y-b/2,z+d/2)] for x,y,z,b,d in secs])
def ly(secs):return lx(secs).rotate((0,0,0),(1,1,0),180)
def profx(pts,x0,x1):return poly(pts,x1-x0,(x1+x0)/2).rotate((0,0,0),(1,1,1),120)
def shift(s,x=0,y=0,z=0):return s.translate((x,y,z))
def spin(s,angle):return s.rotate((0,0,0),(0,0,1),angle)
def round_edge(s,r):
 try:
  a=W(obj=s).edges().fillet(r).val()
  if a.isValid():return a
 except Exception:pass
 return s
def bore(s,x,y,r):return s.cut(disk(x,y,r,500))
def holeX(s,a,b,r):return s.cut(cyl(a,b,r))
def helix(r,p,turns,height,ratio=.65):
 """Cut profile approximated by a trapezoid swept along a helical wire."""
 w=p*ratio/2
 path=Wire.makeHelix(p,p*turns,r)
 ridge=W('XZ').polyline([(r,-w),(r+height,-.12*w),(r+height,.12*w),(r,w)]).close().sweep(path,isFrenet=True).val()
 return ridge.rotate((0,0,0),(0,1,0),90)
palette={'steel':('9eb3c5','alloy',7850),'bright':('d3dee6','stainless',7900),'edge':('869cac','tool',7800),'black':('46596c','forged',7850),'blue':('225776','carbon',7850),'wood':('ce8848','wood',720),'ash':('e5b876','wood',690),'brass':('dca550','brass',8450),'red':('eb532d','poly',1140),'grip':('23303b','rubber',1130),'teal':('008d92','poly',1100),'yellow':('ffb926','poly',1090),'green':('c5e23b','acrylic',1180),'silver':('c5cfdb','al',2700),'wire':('a8b4bd','wire',7850),'satin':('838fa2','carbon',7850),'copper':('b97044','brass',8500),'dark':('1c2934','carbon',7850),'stone':('87979a','abrasive',2500)}
class Build:
 def __init__(self,key):
  self.key=key;self.parts=[];self.dims={};self.note='';self.move={};self.detail=None
 def add(self,name,s,finish,role,move=None,explode=None):
  if isinstance(s,c.Workplane):s=s.val()
  assert not any(a[0]==name for a in self.parts),name
  assert s.isValid() and len(s.Solids())==1 and s.Volume()>0,(self.key,name,s.isValid(),len(s.Solids()),s.Volume())
  self.parts.append((name,s.Solids()[0],finish,role,move,explode))
 def spec(self,note,**kwargs):self.dims=kwargs;self.note=note
 def motion(self,key,axis=(0,0,1),degrees=0,shift=(0,0,0),pivot=(0,0,0),action=''):
  self.move[key]=dict(axis=axis,angle_deg=degrees,translation_mm=shift,pivot_mm=pivot,action=action)
def group(name,values,fn):
 for k,v in values.items():builders[k]=(fn,v)
builders={}
# Double-ended and square-drive spanners. Hex flats lie along Y.
def wrenches(m,v):
 typ,a,b,L,t=v
 def hole(x,af,double=False):
  if double:
   h=1/cos(pi/6)*af/2;l=af/2/cos(pi/12)
   return poly([(x+rr*cos(i*pi/12),rr*sin(i*pi/12)) for i,rr in enumerate([h,l]*12)],t+10)
  return poly(star(x,0,af/sqrt(3)),t+10)
 def gap(x,af,kind,sign):
  if kind=='open':
   h=af/2;return poly([(x+sign*2*af,-h),(x-sign*.17*af,-h),(x-sign*.42*af,-h*.58),(x-sign*.42*af,h*.58),(x-sign*.17*af,h),(x+sign*2*af,h)],t+10)
  if kind=='line':return hole(x,af).fuse(rect(x-af if sign<0 else x,x if sign<0 else x+af,-af*.31,af*.31,t+10))
  return hole(x,af,kind=='bi')
 if typ in ('crow','flare'):
  r=a*(.98 if typ=='crow' else .84);h=9.525/2
  s=union(disk(0,0,r,t),rect(-L-9,0,-10,10,t,0,4))
  s=s.cut(rect(-L-h,-L+h,-h,h,t+3)).cut(gap(0,a,'open' if typ=='crow' else 'line',1))
  m.spec('Nominal flat-to-flat openings. No allowance for coatings or running clearance.',across_flats_mm=a,drive_mm=2*h,offset_mm=L,thickness_mm=t)
 else:
  lkind,rkind={'comb':('open','bi'),'ring':('six','six'),'double':('bi','bi'),'line':('line','line'),'open':('open','open')}[typ]
  r=a*(1.04 if rkind=='open' else .84);rl=b*(1.04 if lkind=='open' else .84)
  s=union(disk(0,0,r,t),disk(-L,0,rl,t),rect(-L,0,-.415*a,.415*a,t*.77))
  s=s.cut(gap(0,a,rkind,1)).cut(gap(-L,b,lkind,-1))
  # Drop-forged central web with a shallow recess.
  for side in (-1,1):s=s.cut(bar(-L+rl+6,0,-r-6,0,a*.48,1.1,side*t*.385))
  m.spec('Straight reference pattern with nominal across-flat geometry. No fit tolerance or offset bend.',right_af_mm=a,left_af_mm=b,head_centres_mm=L,thickness_mm=t)
 m.add('forging',round_edge(s,.23),'steel','Transfers the turning couple through the flats and the connecting web.')
 m.detail=(0,0,0,3.3*a)
group('wrench',{'open_spanner':('open',14,12,128,6),'ring_six':('ring',13,10,129,8),'ring_twelve':('double',19,17,185,10),'line_spanner':('line',12,10,126,8),'combination_spanner':('comb',17,17,164,9),'crowfoot':('crow',17,0,27,9),'flare_crowfoot':('flare',11,0,21,8)},wrenches)
def socket(m,key):
 if key=='opener':
  s=union(rect(-112,0,-12,12,3,0,6),disk(0,0,20,3))
  s=s.cut(poly([(-11,-10),(8,-11),(11,-7),(11,7),(8,11),(-11,10),(-11,6),(-7,5),(-7,-5),(-11,-6)],8,0,1))
  s=bore(s,-102,0,4.3)
  m.add('cap_lifter',round_edge(s,.55),'bright','The internal tooth lifts the crimp as the opposite rim reacts against the crown.')
  m.spec('Planar crown opener. The cap and bottle are external to the model.',gauge_mm=3,head_od_mm=40,hang_hole_mm=8.6)
  m.detail=(0,0,0,53)
 elif key=='socket':
  s=turn([(-30,10.4),(-29,11),(-21,11),(-20.5,10.6),(-19,10.6),(-18.5,11),(-14,11),(-11,12),(0,12),(.5,11.5)])
  s=s.cut(profx(star(0,0,17/sqrt(3)), -13,2)).cut(profx(star(0,0,9.525/sqrt(2),4,pi/4),-31,-17)).cut(cyl(-18,-12,5))
  m.add('socket_body',s,'steel','Connects an internal drive square to a deeper hexagonal working cavity.')
  m.spec('Detent recess and edge relief omitted.',drive_mm=9.525,across_flats_mm=17)
 else:
  grip=round_edge(rect(-166,-62,-11,11,15,0,4),2.5)
  sh=union(bar(-151,0,0,0,13,10),disk(0,0,19,14)).cut(disk(0,0,13.05,20))
  m.add('lever',sh,'steel','Provides the swing arm and journal opening for the rotating drive.')
  m.add('grip',grip.cut(sh),'grip','Forms a hand contact pad around the lever.')
  rotor=disk(0,0,13,15)
  if key=='ratchet_ring':rotor=rotor.cut(poly(star(0,0,13/sqrt(3)),19))
  else:rotor=rotor.fuse(rect(-4.7625,4.7625,-4.7625,4.7625,11,13,0.42))
  m.motion('index',degrees=30,action='Drive insert indexes by 30 degrees relative to the stationary lever.')
  m.add('drive',rotor,'black','Transfers turning moment to the fastener or socket.','index')
  m.spec('Prescribed drive index. Enclosed detent, gear teeth and reversing pawl omitted. This clip shows output travel only.',drive_size_mm=9.525 if key=='ratchet' else 13,head_od_mm=38)
  m.detail=(0,0,0,60)
group('misc',{k:k for k in ['socket','opener','ratchet','ratchet_ring']},socket)
def screwdrv(m,v):
 profile,L,d=v
 r=d/2;u=1 if d>4 else .67
 if profile=='hex':
  s=profx(star(0,0,6/sqrt(3),angle=pi/6),0,98)
  t=spin(profx(star(0,0,6/sqrt(3),angle=pi/6),-31,0),90)
  bend=W('YZ').polyline(star(0,0,6/sqrt(3),angle=pi/6)).close().revolve(90,(-6,0),(-6,1)).val()
  s=union(s,shift(t,-6,-6),bend)
  m.add('hex_bar',s,'black','One leg engages the socket while the other provides the moment arm.')
  m.spec('Uniform six-sided bar with a swept elbow.',across_flats_mm=6,inside_radius_mm=3);return
 # Handle features are axially symmetric except for six broad flutes.
 h=turn([(x*u,y*u) for x,y in [(-111,11),(-109,14),(-102,16),(-37,16),(-27,15),(-18,12),(-13,12),(-9,16),(-5,16),(-4,13)]])
 for th in np.arange(6)*pi/3:
  h=h.cut(barrel:=cyl(-102*u,-30*u,4*u,18*u*cos(th),18*u*sin(th)))
 m.add('grip',h,'teal' if profile!='pz' else 'red','Provides hand torque through a ribbed barrel.',explode=(-1,0,0))
 m.add('ferrule',cyl(-4*u,0,12*u),'grip','Supports the shank at the grip shoulder.')
 if profile=='slot':
  sh=union(cyl(0,L-17,r),lx([(L-17,0,0,d*.70,d*.7),(L-8,0,0,7,2.6),(L,0,0,6,1)]))
 elif profile in ('ph','pz','small'):
  a=L-2*d
  sh=union(cyl(0,a,r),turn([(a,r),(L-d,r*.78),(L,r*.23)]))
  for j in range(4):
   notch=lx([(a+.08,r*1.65,r*1.65,r,r),(L-d,r,r,r*1.42,r*1.42),(L+.1,r,r,r*1.73,r*1.73)])
   sh=sh.cut(notch.rotate((0,0,0),(1,0,0),90*j))
  if profile=='pz':
   for j in range(4):
    sh=sh.fuse(lx([(L-d*1.4,r*.57,0,r*.62,r*.13),(L-.42*d,r*.32,0,r*.5,r*.1)]).rotate((0,0,0),(1,0,0),45+90*j))
 elif profile=='star':
  pts=[(cos(i*pi/6)*r*(.62 if i%2 else .94),sin(i*pi/6)*r*(.62 if i%2 else .94)) for i in range(12)]
  starbit=poly(pts,14,7,.36).rotate((0,0,0),(1,1,1),120)
  sh=cyl(0,L-14,r).fuse(shift(starbit,L-14))
 elif profile=='nut':
  sh=turn([(0,5),(L-23,5),(L-19,7.8),(L,7.8)]).cut(profx(star(0,0,10/sqrt(3)),L-12,L+1)).cut(cyl(1,L-11,3.9))
 else:raise ValueError()
 m.add('shaft_and_tip',sh,'steel','Carries torsion from the handle into the recess or external flats.',explode=(1,0,0))
 m.detail=(L-5,0,0,d*4)
 m.spec('Simplified drive geometry for visual identification. Not a gauged standard bit. Retention inside the grip is idealised.',shaft_mm=L,shaft_diameter_mm=d,tip_family=profile)
group('drivers',{'slotted':('slot',100,6),'phillips':('ph',100,6),'pozidriv':('pz',85,6),'torx':('star',90,5),'precision_driver':('small',55,3),'nut_driver':('nut',108,10),'hex_key':('hex',98,6)},screwdrv)
def impact(m,v):
 kind,L,w,H=v
 # Handle axis X, struck face along Y. Full through-eye, exposed tenon end.
 r=w*.33
 shaft=turn([(-L,r*.90),(-L+4,r*1.20),(-L+18,r*1.24),(-L*.58,r*.99),(-L*.34,r*.88),(-w*1.2,r*.94),(-w*.68,r),(.5*w+1,r)])
 m.add('haft',shaft,'wood' if kind not in ('pick','mattock','maul','sledge') else 'ash','Transfers the hand load to a round tenon seated in the head eye.',explode=(-1,0,0))
 def yrev(seq):return spin(turn(seq),90)
 body=rect(-w/2,w/2,-w*.62,w*.62,w*.91,0,r=w*.12)
 if kind in ('axe','splitting','small','maul'):
  d=1.23 if kind in ('maul','splitting') else .8
  blade=ly([(.47*w,0,0,w*.98,w*.9),(.32*H,0,0,w*1.16,w*.8*d),(.53*H,-.06*w,0,w*1.55,w*.47*d),(.70*H,-.18*w,0,w*2.04,w*.14*d),(.75*H,-.19*w,0,w*2.09,.7)])
  rear=rect(-w*.49,w*.49,-.25*H,-.4*w,w*.87,0,w*.05)
  head=union(body,blade,rear)
 elif kind in ('pick','mattock'):
  bit=ly([(w*.52,0,0,w*.82,w*.77),(.23*H,-.08*w,0,w*.55,w*.47),(.37*H,-w*.36,0,w*.32,w*.27),(.50*H,-w,.0,2.2,2)])
  rev=ly([(w*.52,0,0,w*.8,w*.79),(.24*H,.09*w,0,w*.61,w*.58),(.4*H,.53*w,0,w*.3,w*(1.08 if kind=='mattock' else .52)),(.5*H,w*.91,0,1,w*(1.62 if kind=='mattock' else .6))])
  head=union(body,bit,spin(rev,180))
 elif kind in ('claw','rip'):
  face=yrev([(-H*.47,w*.40),(-H*.45,w*.46),(-H*.368,w*.46),(-H*.32,w*.335),(-H*.19,w*.37),(-w*.45,w*.4)])
  x=-.99*w if kind=='claw' else -.21*w
  claw=ly([(.48*w,0,0,.97*w,.88*w),(.23*H,-.04*w,0,.74*w,.85*w),(.36*H,-.21*w,0,.45*w,.84*w),(.45*H,x*.59,0,.24*w,.85*w),(.53*H,x,0,1.4,.89*w)])
  cut=poly([(.23*H,0),(.55*H,-.17*w),(.55*H,.17*w)],3*w).rotate((0,0,0),(1,1,1),120)
  head=union(body,face,claw.cut(cut))
 elif kind=='ball':
  head=union(body,yrev([(-H*.49,w*.41),(-H*.47,w*.47),(-H*.36,w*.47),(-H*.31,w*.37),(.37*H,w*.37)]),S.makeSphere(.469*w,(0,H*.37,0),angleDegrees1=-90))
 elif kind=='tack':
  head=union(body,yrev([(-.5*H,w*.34),(-H*.45,w*.36),(-.33*H,w*.245),(-.08*H,w*.35)]),ly([(.5*w,0,0,w*.8,w*.79),(.50*H,0,0,w*.21,w*.52)]))
 elif kind=='wood':head=round_edge(rect(-.5*w,.5*w,-.5*H,.5*H,.9*w,0,7),3)
 elif kind=='rubber':head=yrev([(-.5*H,.59*w),(-.45*H,.66*w),(.45*H,.66*w),(.50*H,.59*w)])
 else:
  head=profx(star(0,0,w*.526,8,pi/8),-H*.5,H*.5).rotate((0,0,0),(0,0,1),90)
  head=round_edge(head,2)
 head=holeX(head,-L,L,r+.12)
 m.add('head',head,'wood' if kind=='wood' else ('grip' if kind=='rubber' else 'black'),'Concentrates impact at the working end and locates the handle through its eye.',explode=(.2,0,0))
 m.spec('Round teaching eye and one-piece head. Retention wedge, grain selection and edge honing are outside the CAD scope.',haft_to_eye_mm=L,eye_diameter_mm=2*r+.24,tenon_mm=2*r)
 m.detail=(-w*.34 if kind in ['pick','mattock'] else 0,0,0,H*1.44)
group('striking',{'pickaxe':('pick',850,55,489),'pick_mattock':('mattock',801,58,420),'axe':('axe',705,50,185),'hatchet':('small',344,38,140),'split_axe':('splitting',774,56,207),'maul':('maul',854,63,238),'claw':('claw',307,31,129),'rip_hammer':('rip',337,33,137),'ball_peen':('ball',305,30,105),'tack_hammer':('tack',247,20,118),'mallet':('wood',295,68,131),'rubber_mallet':('rubber',305,47,98),'club':('club',242,47,105),'sledge':('sledge',852,68,149)},impact)
def shovel(m,v):
 style,w,L=v
 # Tapering thin dished blade. Cross sections have constant sheet gauge.
 def shell(x,y,up,h):
  curve=[(-y,up),(-y*.76,up*.28),(-y*.33,0),(y*.33,0),(y*.76,up*.28),(y,up)]
  return [(x,b,z+h) for b,z in curve]+[(x,b,z) for b,z in curve[::-1]]
 g=2
 rr=style=='round'
 blade=loft([shell(-10,w*.34,20,g),shell(45,w*.5,35,g),shell(220,w*.5,18 if rr else 30,g),shell(273,w*(.32 if rr else .49),9,g),shell(315 if rr else 285,w*(.035 if rr else .485),1.3,g)])
 m.add('blade',blade,'blue','Collects soil in a dished sheet. Lateral lips limit spillage.')
 ferrule=shift(turn([(-145,20),(-137,20),(-128,18),(-6,18),(24,14),(93,6)]),0,0,20)
 ferrule=holeX(shift(ferrule,0,0,-20),-150,-15,15.2)
 ferrule=shift(ferrule,0,0,20)
 m.add('socket',ferrule,'steel','The tapered collar transfers bending into the centre of the blade.')
 m.add('shaft',cyl(-L,-15,15,0,20),'ash','Connects the socket to the end grip.',explode=(-.3,0,0))
 top=bar(-L-86,-58,-L-86,58,25,29,20)
 for sign in [-1,1]:top=union(top,bar(-L-9,sign*7,-L-86,sign*60,18,23,20))
 m.add('d_grip',top,'red','Provides a transverse handhold at the upper end.',explode=(-.85,0,0))
 m.detail=(122,0,15,522)
 m.spec('Ruled sheet and socket. Weld fillets and pins excluded.',blade_width_mm=w,shaft_diameter_mm=30,vertical_sheet_gauge_mm=2)
group('garden',{'round_shovel':('round',230,755),'square_shovel':('square',266,713)},shovel)
def pivots(m,v):
 kind,L,B,t=v
 scissors=kind in ('scissors','shears','embroidery')
 R=7 if scissors else 10
 pin=2.5 if scissors else 3.5
 # Two opposing blade/lever plates sit on either side of the pivot plane.
 for i in (0,1):
  side=1-2*i;pos='upper' if i==0 else 'lower';key='leaf_'+str(i+1);z=(t/2+.03)
  if scissors:
   tip=poly([(-.2*R,-.48*R),(B*.60,-.28*R),(B,-.06*R),(B*.77,.79*R),(B*.16,R*1.19),(0,R*.85)],t,z)
   handle=bar(-.2*R,0,-.67*L,-.16*L,R*1.3,t,z)
   leaf=union(tip,handle,disk(0,0,R*1.14,t,z))
   offset=.192*L
   length=L*(.26 if kind=='shears' and i==0 else .18)
   outer=bar(-.82*L,-offset,-.82*L+length,-offset,offset*1.84,t*2.1,z)
   inner=bar(-.82*L,-offset,-.82*L+length,-offset,offset*1.25,t*3,z)
   cover=outer.cut(inner)
   leaf=leaf.cut(outer)
  else:
   endwidth={'long':2,'comb':7,'wire':2,'snips':3}.get(kind,5)
   if kind in ['wire','snips']:
    jaw=[(-3,-3),(B*.45,.2),(B,1.3),(B*.77,10),(B*.25,12),(0,10)]
   else:
    jaw=[(-4,-4),(R,0),(B,0),(B,endwidth),(B*.45,R*.86),(R*.76,R*1.17),(0,R)]
   leaf=union(disk(0,0,R*1.14,t,z),poly(jaw,t,z),poly([(-5,7),(-L*.31,-7),(-L*.62,-15),(-L,-19),(-L,-28),(-L*.57,-24),(-L*.25,-17),(2,-6)],t,z,1.5))
   if kind=='comb':leaf=leaf.cut(disk(21,0,5.5,50))
   cover=union(bar(-L,-23,-L*.60,-20,17,2*t,z),bar(-L*.60,-20,-L*.315,-12,17,2*t,z))
   cover=round_edge(cover,2.5).cut(leaf)
   # Relief on the inner face accommodates the opposed plate. Jaw pads restore contact width.
   if kind in ('comb','long'):
    q=rect(R+3,B-.5,.05,endwidth*.78,t-.13,-t/2)
    if kind=='comb':q=q.cut(disk(21,0,5.5,50))
    # Keep the leading section that reaches the tip.
    q=max(q.Solids(),key=lambda a:a.Center().x)
    leaf=union(leaf,q.translate((0,0,.15)))
  leaf=bore(leaf,0,0,pin+.07)
  base=(3 if scissors else 4.5)
  def place(sh):
   if i:sh=sh.rotate((0,0,0),(1,0,0),180)
   return spin(sh,side*base)
  m.motion(key,degrees=side*(14 if scissors else 10),action='Open this arm about the common pin and return.')
  m.add(pos+'_arm',place(leaf),'bright' if scissors else 'steel','Carries the working edge and rotates about the pivot.',key,(0,0,side*.55))
  m.add(pos+'_grip',place(cover),'teal' if scissors else 'red','Transfers finger or palm force to the lever arm.',key,(-.64,0,side*.65))
 cap=union(disk(0,0,pin,2*t+.2),disk(0,0,pin*1.8,1.3,t+.75),disk(0,0,pin*1.41,1.2,-t-.7))
 cap=cap.cut(rect(-pin*1.3,pin*1.3,-.52,.52,1,t+1.38))
 m.add('pivot_pin',cap,'brass','Locates the revolute axis and holds the two layers together.',None,(0,0,1.55))
 m.detail=(B*.39,0,0,1.93*B)
 m.spec('Two rigid offset layers with an integral pin head. Jaw meeting, cutting bevels, serrations and elastic blade set are idealised. The animation is an opening cycle.',pivot_diameter_mm=pin*2,plate_mm=t,tip_station_mm=B,angular_change_per_arm_deg=14 if scissors else 10)
group('lever',{'scissors':('scissors',91,80,2.4),'fabric_shears':('shears',108,108,3),'embroidery_snips':('embroidery',69,33,1.7),'combination_pliers':('comb',120,44,6.5),'long_nose':('long',107,73,5),'diagonal':('wire',111,25,6),'tin_snips':('snips',151,57,7)},pivots)
def fastener(m,v):
 kind,d,L,p,af=v
 r=d/2;root=r-.52*p
 taper=kind in ('wood','sheet','chip','lag','dry')
 start=0
 if kind in ('hex','full','lag','flange'):
  h=.66*d
  head=profx(star(0,0,af/sqrt(3)), -h,0)
  if kind=='flange':head=head.fuse(cyl(-1.3,0,1.12*d))
  head=round_edge(head,.22)
  if kind in ('hex','lag'):start=L*.35
 elif kind=='carriage':
  h=.50*d;head=union(turn([(-h,r*.35),(-h*.89,r),(-h*.55,1.72*r),(-.6,2*r),(0,2*r)]),rect(0,d*.53,-r,r,d))
  start=d*.53
 elif kind=='cap':
  h=d;head=turn([(-d,r*1.48),(-d*.9,r*1.62),(0,r*1.62)])
  head=head.cut(profx(star(0,0,af/sqrt(3)),-h-1,-h*.38))
 elif kind in ('flat','wood','chip','dry'):
  h=d*.58
  head=turn([(-h,d),(-h+.35,d),(0,r)])
  if kind=='wood':start=L*.29
 elif kind in ('machine','sheet'):
  h=d*.65
  head=turn([(-h,.57*d),(-h*.90,.79*d),(-h*.70,d*.898),(-.16*h,d*.94),(0,d*.93)])
 elif kind in ('stud','set'):
  head=None
 if kind in ('flat','wood','chip','machine','sheet','dry'):
  cut=rect(-h-1,-.4*h,-d*.71,d*.71,d*.21)
  if kind!='machine':cut=cut.fuse(cut.rotate((0,0,0),(1,0,0),90))
  head=head.cut(cut)
 end=L-1.42*d if taper else L-.50*p
 core=turn([(0,r),(start,r),(start+.32*p,root),(end,root),(L,.12 if taper else root*.87)]) if start else turn([(0,root),(end,root),(L,.12 if taper else root*.87)])
 if kind=='set':core=core.cut(profx(star(0,0,af/sqrt(3)),-1,d*.58))
 # Solid helical ridge of constant section on a reduced shank.
 beginning=start+(.85 if start else .46)*p
 band=shift(helix(root-.08*p,p,(end-beginning-.43*p)/p,.6*p,.825),beginning)
 shank=core.fuse(band)
 s=shank if head is None else head.fuse(shank)
 m.motion('lead',axis=(1,0,0),degrees=720,shift=(p*2,0,0),action='Two forward turns about the shank and two turns back in a virtual single-start thread.')
 m.add('threaded_body',s,'black' if kind in ('cap','dry','set') else ('brass' if kind=='wood' else 'steel'),'Combines head or drive interface, core and helical ridge in one solid.','lead')
 m.spec('Right-hand single-start ridge with a trapezoidal teaching profile. Crest truncation, runout and point are illustrative. Travel is in free space, without substrate or preload.',major_diameter_mm=d,core_diameter_mm=2*root,pitch_mm=p,starts=1,underseat_to_end_mm=L,thread_helix_start_mm=beginning,**({'driver_af_mm':af} if af else {}))
 m.detail=(.22*d,0,0,3.8*d)
group('thread',{ 'hex_bolt':('hex',10,48,1.5,16),'hex_full':('full',8,25,1.25,13),'flange_bolt':('flange',8,22,1.25,13),'carriage':('carriage',8,36,1.25,0),'wood_screw':('wood',5,36,2,0),'chipboard':('chip',4,28,1.7,0),'machine':('machine',6,19,1,0),'flat_head':('flat',5,16,.8,0),'socket_cap':('cap',8,23,1.25,6),'self_tapping':('sheet',4.8,16,1.55,0),'lag':('lag',8,50,2.8,13),'stud':('stud',10,39,1.5,0),'set_screw':('set',8,12,1.25,4),'drywall':('dry',3.5,28,1.4,0)},fastener)
def nail(m,v):
 kind,L,d,hd,h=v;r=d/2
 if kind=='washer':
  obj=cyl(-.8,.8,8).cut(cyl(-1,1,4.2))
  m.add('annulus',round_edge(obj,.09),'bright','Spreads bearing pressure across the annular contact patch.')
  m.spec('Plain M8 clearance example. Edge radii are nominal.',bore_mm=8.4,outside_mm=16,gauge_mm=1.6)
  return
 if kind=='nut':
  s=round_edge(profx(star(0,0,13/sqrt(3)),-3.25,3.25),.22)
  s=s.cut(cyl(-5,5,3.43))
  s=s.cut(shift(helix(3.36,1.25,7,.72,.86),-4.2))
  m.add('threaded_nut',s,'steel','Transfers force between the simplified internal thread and the bearing face.')
  m.spec('Illustrative internal helix. Not a certified or tolerance-matched thread pair.',nominal_thread_mm=8,pitch_mm=1.25,af_mm=13,thickness_mm=6.5)
  return
 seq=[(-h,hd*.45),(-.7*h,hd/2),(0,hd/2),(0,r)]
 if kind=='tack':seq=[(-h,.2*hd),(-.8*h,.35*hd),(-.28*h,hd/2),(0,hd/2),(0,r)]
 if kind=='duplex':seq.extend([(7,r),(7,hd/2),(8.3,hd/2),(8.3,r)])
 if kind=='rings':
  for j in range(32):seq.extend([(9+j*1.3,r),(9.2+j*1.3,r+.287),(10.1+j*1.3,r)])
 seq.extend([(L-1.4*d,r),(L,.045)])
 s=turn(seq)
 m.motion('entry',shift=(L*.36,0,0),action='Straight approach along the shank then withdrawal. No impact model.')
 m.add('driven_shank',s,'copper' if kind=='tack' else 'wire','The head receives force and the tapered shank transfers load to the work.','entry')
 m.spec('Conical point and axisymmetric head. Motion illustrates the line of entry only.',under_head_mm=L,shank_mm=d,head_diameter_mm=hd,head_height_mm=h)
 m.detail=(1 if kind!='rings' else 15,0,0,3.2*hd)
group('nail',{'common_nail':('plain',63.5,3.33,7.2,1.5),'box_nail':('plain',54,2.5,6.1,1.1),'finish_nail':('finish',48,2,3.2,2.1),'brad':('finish',23,1.2,1.65,1.2),'roof_nail':('roof',32,3,11,1.5),'duplex_nail':('duplex',75,3.8,8.3,1.55),'ring_nail':('rings',64,3.1,7.7,1.3),'tack':('tack',13,1.6,9,3),'washer':('washer',0,0,0,0),'nut':('nut',0,0,0,0)},nail)
def saw(m,v):
 kind,L,H,t,tpi=v
 if kind in ('bow','strip'):
  pitch=25.4/tpi;R=6.5;n=floor((L-19)/pitch)
  teeth=[(10+j*pitch+u*pitch,-R-(.38*pitch if u else 0)) for j in range(n) for u in (0,.73)]
  blade=poly([(-6,-R),*teeth,(L+6,-R),(L+6,R),(-6,R)],t)
  for x in (0,L):blade=bore(blade,x,0,2.05)
  m.add('blade',blade,'blue','The hole pair transfers axial tension and the fine teeth remove chips.',explode=(0,-.55,0))
  if kind=='bow':
   frame=poly([(-19,10),(5,10),(12,75),(L-8,75),(L-4,10),(L+11,10),(L+11,95),(-19,95)],10,0,3)
   m.add('bow',frame,'silver','Holds the two blade anchors apart and supplies throat clearance.')
   for j,x in enumerate((0,L)):
    leg=rect(x-6,x+5,-6,11,9,0,2).cut(rect(x-7,x+6,-10,7,t+.25))
    leg=bore(leg,x,0,2.05).cut(frame)
    m.add('clevis_'+str(j+1),leg,'black','Captures the end of the blade and supports the pin in two side walls.',explode=(0,0,.56))
    m.add('pin_'+str(j+1),disk(x,0,2,11),'brass','Passes through the mounting hole to carry the blade tension.',explode=(0,0,-.6))
   handle=bar(-39,16,-19,83,28,17)
   m.add('grip',handle.cut(frame),'red','Locates the hand below the bow rail.',explode=(-.55,0,0))
  m.detail=(4,0,0,37);m.spec('Nominal pin spacing. Straight tooth line. Tooth set, blade tension and adjuster omitted.',pin_spacing_mm=L,tpi=tpi,plate_mm=t,blade_body_width_mm=13)
  return
 pitch=25.4/tpi;n=int((L-10)/pitch)
 teeth=[(6+j*pitch+u*pitch,-(.48*pitch if u else 0)) for j in range(n) for u in (0,.8 if kind=='rip' else .5)]
 blade=poly([(-19,0),*teeth,(L,0),(L,H*(.46 if kind in ('rip','cross') else 1)),(-19,H)],t)
 body=poly([(-18,-8),(16,-8),(21,12),(3,24),(3,H-14),(16,H+4),(-34,H+5),(-81,H-4),(-86,H-24),(-59,4)],24,0,5)
 hole=poly([(-61,H-15),(-25,H-13),(-30,16),(-46,17),(-69,H-26)],40,0,5)
 body=body.cut(hole)
 for y in [H*.27,H*.76]:
  blade=bore(blade,-8,y,3.16)
  body=bore(body,-8,y,3.16)
  m.add('rivet_'+('low' if y<H/2 else 'high'),union(disk(-8,y,3.05,25),disk(-8,y,6,1.5,12.75)),'brass','Locates the plate against pullout in the grip.',explode=(0,0,1.25 if y<H/2 else -.91))
 m.add('grip',body.cut(blade),'wood' if kind in ['rip','tenon'] else 'teal','The enclosed opening keeps the fingers behind the teeth.',explode=(-.8,0,0))
 m.add('saw_plate',blade,'steel','A thin plate carries the repeated working teeth along its lower edge.',explode=(.43,0,0))
 if kind in ['tenon','dovetail']:
  m.add('back',rect(18,L,H-11,H+4,7).cut(blade),'brass','Stiffens the upper edge and limits available depth.',explode=(.43,.6,0))
 m.spec('Constant-pitch teeth shown without side set or alternating bevel. Grip cheek clearance is idealised.',toothed_plate_length_from_datum_mm=L,heel_height_mm=H,tpi=tpi,plate_mm=t,tooth_count=n)
 m.detail=(45,6,0,55)
group('saws',{'rip_saw':('rip',505,119,1.1,6),'crosscut':('cross',412,112,1,10),'tenon_saw':('tenon',306,92,.72,12),'dovetail_saw':('dovetail',218,76,.45,16),'hacksaw':('bow',300,13,.65,24),'hacksaw_blade':('strip',250,13,.6,18)},saw)
def blades(m,v):
 k,w,t=v
 if k=='rotary':
  s=disk(0,0,22.5,t).cut(disk(0,0,4,9))
  for i in [-1,1]:s=s.cut(rect(-1.25,1.25,-5.3 if i<0 else 0,0 if i<0 else 5.3,4))
  m.spec('Nominal disc with keyed hub. No guard or handle.',outside_diameter_mm=45,hub_bore_mm=8,thickness_mm=t)
 elif k=='plane':
  s=poly([(-150,-w*.42),(-138,-w/2),(0,-w/2),(0,w/2),(-138,w/2),(-150,w*.42)],t)
  s=s.cut(union(bar(-117,0,-45,0,10,10),disk(-45,0,10,10)))
  s=s.cut(poly([(-6,-t*.5),(1,t*.655),(1,-5),(-6,-5)],w*2).rotate((0,0,0),(1,0,0),90))
  m.spec('Slotted iron. Final honing and cap iron excluded.',iron_mm=150,width_mm=w,thickness_mm=t)
 elif k=='snap':
  s=poly([(-50,-w/2),(57,-w/2),(46,w/2),(-50,w/2)],t)
  s=bore(s,-43,0,2.55)
  for j in range(8):
   x=46-10*j
   s=s.cut(poly([(x,-w/2-1),(x+.34,-w/2-1),(x-11+ .34,w/2+1),(x-11,w/2+1)],.16,t*.5))
  m.spec('Segment lines represented by shallow straight grooves. Residual strength is not evaluated.',width_mm=w,thickness_mm=t,score_count=8)
 elif k=='utility':
  s=poly([(-30,-w/2),(30,-w/2),(17,w/2),(-17,w/2)],t)
  for x in (-6.5,6.5):s=bore(s,x,w/2,2.6)
  m.spec('Reversible blade envelope with holder notches.',base_length_mm=60,spine_mm=34,width_mm=w,thickness_mm=t)
 elif k=='hook':
  s=poly([(-28,7),(-19,-8),(11,-8),(16,-6),(18,-2),(24,-9),(26,-3),(24,4),(19,8),(-22,8)],t)
  s=bore(s,-8,8,2);s=bore(s,5,8,2)
  m.spec('Hook and retention features shown in plan. Cutting grind omitted.',width_mm=w,thickness_mm=t)
 elif k=='craft':
  s=poly([(-18,-3.2),(0,-3.2),(22,-4),(5,4),(-18,3.2)],t).cut(bar(-14,0,-3,0,1.7,5))
  m.spec('Slotted narrow craft insert. Bevel omitted.',width_mm=w,thickness_mm=t)
 else:
  s=rect(-20,20,-w/2,w/2,t).cut(bar(-6,1,6,1,3,2))
  m.spec('Scraper plate only. The holder and edge grind are omitted.',width_mm=40,depth_mm=w,thickness_mm=t)
 m.add('cutting_insert',s,'steel','Presents a replaceable edge with registration geometry for a matching holder.')
group('blades',{'snap':('snap',18,.5),'trapezoid':('utility',19,.6),'hook_blade':('hook',17,.6),'rotary':('rotary',45,.35),'craft_blade':('craft',8,.38),'scraper':('scrape',19,.3),'plane_iron':('plane',50,3)},blades)
def chisel(m,v):
 style,w,t,L=v
 if style in ('cold','point','cape','brick','diamond'):
  handle=profx(star(0,0,10.5,8,pi/8),-L,-47)
  tip=lx([(-47,0,0,17,17),(-24,0,0,w,max(t,2)),(-10,0,0,w,t),(0,0,0,w,.62)])
  s=handle.fuse(tip)
  m.add('struck_body',s,'black','Transmits a blow from the octagonal stock to the local contact edge.')
  m.spec('Idealised solid steel chisel with a straight working bevel. Hardness gradient and tip honing omitted.',edge_span_mm=w,nose_stock_mm=t,length_mm=L)
  m.detail=(-10,0,0,max(55,w*1.48));return
 # Turned handle, brass ferrule and socketed steel blade with integral shoulder.
 grip=turn([(-116,11),(-113,14),(-103,15.8),(-89,16.4),(-64,15.3),(-38,12),(-27,12),(-20,14.5),(-15,14.5),(-14,11),(-1,11),(0,10.8)])
 grip=grip.cut(cyl(-32,1,4.1))
 m.add('handle',grip,'wood','Provides axial guidance and surrounds the tang.',explode=(-.8,0,0))
 m.add('ferrule',cyl(-13,0,12.6).cut(cyl(-14,1,11.03)),'brass','Reinforces the neck against splitting around the tang.',explode=(0,.64,0))
 body=turn([(-30,4),(0,4),(0,10),(4,10),(6,8)])
 a=L-t/tan(radians(30 if style=='mortise' else 25))
 if style in ('gouge','veiner','vtool'):
  if style=='vtool':
   cross=[(-w/2,5),(0,-w*.5),(w/2,5),(w/2-1.4,6),(0,-w*.5+2.6),(-w/2+1.4,6)]
  else:
   cross=[(w*.5*cos(pi*i/20),-w*.5*sin(pi*i/20)+3) for i in range(21)]+[((w*.5-t)*cos(pi*i/20),-(w*.5-t)*sin(pi*i/20)+3) for i in range(20,-1,-1)]
  blade=profx(cross,6,L)
  blade=blade.cut(poly([(L-9,10),(L+2,-12),(L+4,-12),(L+4,15),(L-9,15)],w*3).rotate((0,0,0),(1,0,0),90))
 elif style=='bench':
  def pts(x,b,z,cut):
   return [(x,-b,-t/2),(x,b,-t/2),(x,b,-t/2+z*.3),(x,b-cut,z-t/2),(x,-b+cut,z-t/2),(x,-b,-t/2+z*.3)]
  blade=loft([pts(6,5,t,1),pts(26,w/2,t,t*.73),pts(a,w/2,t,t*.73),pts(L,w/2,.16,.1)])
 else:
  blade=lx([(6,0,0,min(w,11),t),(26,0,0,w,t),(a,0,0,w,t),(L,0,-t*.5+.065,w,.13)])
  if style=='skew':
   blade=blade.cut(poly([(L-26,-w),(L+12,w),(L+20,w),(L+20,-w)],t*2))
 s=body.fuse(blade)
 m.add('tang_and_blade',s,'steel','Transfers force through the shoulder to the shaped working profile.',explode=(.60,0,0))
 m.detail=(L-11,0,0,max(w*2.5,44))
 m.spec('Representative profile. Cutting land and ferrule fit simplified. No sharpening tolerance.',working_width_mm=w,stock_mm=t,projection_nominal_mm=L,tang_diameter_mm=8)
group('cut',{'bench':('bench',19,5,121),'mortise':('mortise',10,14,132),'firmer':('firmer',16,6,118),'paring':('paring',24,4,210),'framing':('framing',38,8,251),'skew':('skew',16,4,121),'gouge':('gouge',18,2.4,114),'veiner':('veiner',6,1.1,96),'v_tool':('vtool',14,2.6,102),'cold':('cold',20,9,170),'cape':('cape',5,12,163),'brick':('brick',76,8,213),'point_chisel':('point',.86,5,205)},chisel)
def needle(m,v):
 kind,L,d,e,b=v
 r=d/2
 end=L*(.93 if kind=='blunt' else .845)
 s=turn([(0,b*.45),(.53*b,b),(e+b,b),(e+2.1*b,r),(end,r),(L-.33*r,r*.64 if kind=='blunt' else .035),(L,.32*r if kind=='blunt' else .02)])
 # Through-eye, long axis along the shaft.
 s=s.cut(bar(.87*b,0,e+.21*b,0,.92*b,6))
 m.add('needle',s,'bright','The eye carries thread while the point opens a path or follows an existing gap.')
 m.detail=(e*.55,0,0,e*1.58+2*d)
 m.spec('Unthreaded needle with a formed eye and idealised round section. Sizes are design examples, independent of maker codes.',length_mm=L,shaft_diameter_mm=d,eye_slot_width_mm=b*.92,eye_outer_width_mm=2*b,point=kind)
group('needles',{'sharp':('sharp',35,.54,2,.40),'between':('sharp',26,.56,1.6,.41),'crewel':('sharp',39,.8,5,.685),'tapestry':('blunt',46,1.2,9,1.12),'chenille':('sharp',42,1.04,7,.89),'darning':('sharp',56,1.03,6.8,.92)},needle)
def measure(m,key):
 if key in ('rule','square','comb'):
  L=150 if key=='rule' else 200
  # A single extruded section carries 1 mm pitch top engraving. Five and ten millimetre ticks are lengthened.
  base=rect(0,L,-10,10,1.35)
  grooves=[rect(x-.08,x+.08,10-(7 if x%10==0 else 5 if x%5==0 else 2.9),10.3,.24,.665) for x in range(1,L)]
  base=base.cut(c.Compound.makeCompound(grooves))
  base=bore(base,L-7,-3,2.3)
  m.add('graduated_strip',base,'bright','The straight reference edge and one-millimetre tick pitch establish a length datum.')
  if key!='rule':
   s=rect(-7,20,-103,-10,14,0,1) if key=='square' else poly([(-40,-10),(38,-10),(38,-76),(24,-76)],15)
   m.add('stock',s,'wood' if key=='square' else 'black','References the work edge for a perpendicular layout line.')
  m.detail=(L-17,1,0,39)
  m.spec('Engraved one-millimetre divisions. Numeric printing and traceable calibration excluded.',length_mm=L,scale_width_mm=20,thickness_mm=1.35,division_mm=1)
 elif key=='spirit':
  frame=round_edge(rect(-202,202,-24,24,20,0,4),1)
  frame=frame.cut(rect(-32,32,-11,11,24,0,3))
  frame=frame.cut(rect(-170,-146,-18,18,30,0,4))
  for j,x in enumerate([-101,101]):frame=frame.cut(bar(x-24,0,x+24,0,21,28))
  m.add('box_section',frame,'silver','Locates the vertical and horizontal vial windows relative to a straight sole.')
  for side in (-1,1):
   m.add('end_'+('left' if side<0 else 'right'),rect(202*side-4+4*side,202*side+4+4*side,-24,24,20,0,2),'grip','Cushions the exposed end of the frame.',explode=(side*.66,0,0))
  for j,half in enumerate([32,18]):
   def locate(ob):return shift(spin(ob,90),-158) if j else ob
   rad=7
   # Opaque proxy cylinder, no internal liquid. White bead at the upper surface.
   tube=cyl(-half,half,rad)
   for x in (-6,6):tube=tube.cut(cyl(x-.7,x+.7,7.5).cut(cyl(x-.7,x+.7,6.2)))
   m.add('vial_'+str(j+1),locate(tube),'green','Represents the visible vial and two index grooves. The bright bead is a bubble proxy.',explode=(0,0,.47))
   m.add('indicator_'+str(j+1),locate(bar(-2,0,2,0,4,1,7.5)),'bright','Shows the centred reference reading. No fluid dynamics are solved.',explode=(0,0,.88))
  m.detail=(0,0,0,86)
  m.spec('Opaque vial proxies with centred indicators and solid-web frame. No calibration claim. The two axes illustrate level and plumb.',length_mm=420,frame_height_mm=48,index_centres_mm=12)
 elif key=='hose':
  def path():
   return W('XY').moveTo(-120,180).lineTo(-120,0).threePointArc((0,-120),(120,0)).lineTo(120,180).wire()
  wall=W('XZ',origin=(-120,180,0)).circle(7).circle(5).sweep(path(),isFrenet=True).val()
  m.add('tube',wall,'teal','Connects two open vertical columns. Its bore follows a continuous U bend.')
  for a in [-120,120]:
   nm='left' if a<0 else 'right'
   sleeve=rect(a-11,a+11,101,180,3,-8.5,1.4)
   m.add(nm+'_backing',sleeve,'silver','Provides a datum for comparing the two meniscus positions.')
   m.add(nm+'_datum',rect(a-10,a+10,148,151,1,7.5),'yellow','Represents a matched free-surface elevation using an exterior marker.')
  m.spec('Short U-shaped teaching section. The exterior marks replace the hidden liquid surfaces. Gravity is along negative Y in this elevation model.',bore_mm=10,outside_mm=14,leg_centres_mm=240,reference_height_mm=149.5)
 else:raise ValueError()
group('measure',{k:k for k in ['rule','square','spirit','hose']},measure)
def clamp(m,v):
 # Rigid C-frame with opposed pad. Thread line on X.
 frame=poly([(-86,11),(-86,-68),(38,-68),(38,12),(19,12),(19,-49),(-65,-49),(-65,11)],21,0,4)
 frame=frame.cut(cyl(-95,-56,6.15))
 m.add('frame',frame,'blue','Closes the load path between the threaded boss and the fixed anvil.')
 p=2
 sh=union(cyl(-162,0,5),cyl(-164,-148,9),shift(helix(4.94,p,25,1.06),-104))
 sh=bore(sh,-156,0,2.75)
 m.motion('spindle',axis=(1,0,0),degrees=1080,shift=(6,0,0),action='Three screw turns produce 6 mm free closure in this ideal guide.')
 m.motion('pad',shift=(6,0,0),action='The swivel pad follows the moving spindle without rotating.')
 m.add('spindle',sh,'steel','A helical thread advances along the horizontal bore.','spindle',(-.82,0,0))
 m.add('pad',turn([(0,6),(3,11),(7,11)]),'black','Distributes compressive load over the workpiece.','pad',(0,.55,0))
 m.add('tommy_bar',union(disk(-156,0,2.5,80),disk(-156,0,4,4,42),disk(-156,0,4,4,-42)),'bright','Passes through the spindle to apply a torque.','spindle',(0,0,1.44))
 m.spec('Kinematic study. Short threaded section of the spindle passes through an ideal guide bore. Internal female threads and pad retention omitted.',major_diameter_mm=12,pitch_mm=2,starts=1,nominal_initial_gap_mm=12)
 m.detail=(-3,0,0,88)
group('bench',{'g_clamp':1},clamp)
