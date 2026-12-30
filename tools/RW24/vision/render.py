import bpy,json,math,mathutils,sys,os,numpy as np
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree
D=Path(__file__).resolve().parents[2];M=D/'machines'/'machine_007_ratchet_wrench_head'
L=D/'parts_library'
info=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
items={a['instance_id']:a for a in info}
def setup(path):
 global sc,objs,cam
 bpy.ops.wm.read_factory_settings(use_empty=True)
 sc=bpy.context.scene;sc.render.fps=24;sc.frame_set(0)
 bpy.ops.import_scene.gltf(filepath=str(path.resolve()),merge_vertices=False)
 bpy.context.view_layer.update()
 objs=[o for o in sc.objects if o.type=='MESH']
 print('IMPORTED',path,[(o.name,len(o.data.polygons)) for o in objs],flush=True)
 sc.render.engine='CYCLES'
 sc.cycles.max_bounces=4;sc.cycles.diffuse_bounces=2;sc.cycles.use_denoising=False
 sc.render.film_transparent=True
 sc.render.image_settings.file_format='PNG'
 sc.render.image_settings.color_mode='RGBA'
 sc.view_settings.view_transform='AgX'
 sc.view_settings.look='AgX - Medium High Contrast'
 sc.world=bpy.data.worlds.new('studio');sc.world.use_nodes=True
 sc.world.node_tree.nodes['Background'].inputs[0].default_value=(.88,.92,1,1)
 sc.world.node_tree.nodes['Background'].inputs[1].default_value=.65
 ca=bpy.data.cameras.new('Orthographic camera');ca.type='ORTHO';ca.clip_start=.0001;ca.clip_end=100
 cam=bpy.data.objects.new('camera',ca);sc.collection.objects.link(cam);sc.camera=cam
def point(o,loc,target,up='Y'):
 o.location=loc
 o.rotation_euler=(Vector(target)-Vector(loc)).to_track_quat('-Z',up).to_euler()
def lamp(loc,pow,size,t,z):
 obj=bpy.data.lights.new('Light',type='AREA')
 obj.energy=pow*z*z;obj.shape='DISK';obj.size=size*z
 o=bpy.data.objects.new('Light',obj);sc.collection.objects.link(o);point(o,t+Vector(loc)*z,t)
def render(name,view,res,samples,margin=1.105,which=None,hide=(),crop=None):
 u=Vector(view).normalized()
 x=Vector((0,0,1)).cross(u).normalized() if abs(u[2])<.99999 else Vector((1,0,0))
 y=u.cross(x)
 t=Vector((0,0,0))
 tocam=np.array([list(x),list(y),list(u)],dtype=float)
 mm=[]
 for o in objs:
  o.hide_render=(which!=None and o!=which) or items[o.name]['mask_id'] in hide
  if o.hide_render:continue
  mat=np.array(o.matrix_world)
  p=np.empty(len(o.data.vertices)*3,dtype='f');o.data.vertices.foreach_get("co",p)
  p=p.reshape((-1,3))@(tocam@mat[:3,:3]).T+tocam@mat[:3,3]
  mm.extend((p.min(0),p.max(0)))
 lo=np.min(mm,axis=0);hi=np.max(mm,axis=0)
 t=Vector(tocam.T@((hi+lo)/2))
 z=max(hi-lo)
 sc.cycles.samples=samples
 cam.data.ortho_scale=max((hi-lo)[:2])*margin
 cam.location=t+u*5*z
 if crop:
  t=Vector(crop[0])*.001
  cam.data.ortho_scale=crop[1]*.001
  cam.location=t+u*1.2
 cam.rotation_euler=mathutils.Matrix(tocam.T.tolist()).to_euler()
 for l in [o for o in sc.objects if o.type=='LIGHT']:bpy.data.objects.remove(l,do_unlink=True)
 lamp((.4,-1.1,1.8),47,1.45,t,z)
 lamp((-1.2,1,1.6),40,1.15,t,z)
 lamp((1.6,1,.8),20,1.1,t,z)
 lamp((-.2,-1.2,-.65),7,1.5,t,z)
 sc.render.resolution_x=res;sc.render.resolution_y=res
 sc.render.filepath=str(name.resolve())
 bpy.ops.render.render(write_still=True)
 return dict(image=name.name,width_px=res,height_px=res,projection='orthographic',frame_width_mm=cam.data.ortho_scale*1000,camera_position_mm=list(cam.location*1000),target_mm=list(t*1000),camera_right=list(x),camera_up=list(y),towards_camera=list(u))

sys.path.insert(0,str(D/'tools'))
from kinematics import transform
def pose(a):
 for o in objs:
  r=items[o.name]
  t,q,scale=transform(r['translation_mm'],r['motion_group'],a or 0.)
  if a is None:t=r['exploded_translation_mm']
  o.animation_data_clear()
  o.parent=None
  o.matrix_world=mathutils.Matrix.LocRotScale(Vector(t)*.001,mathutils.Quaternion((q[3],*q[:3])) @ mathutils.Quaternion((1,0,0),-math.pi/2),Vector([scale[0]*.001,.001,.001]))
 bpy.context.view_layer.update()
def dump(name,content):name.write_text(json.dumps(content,ensure_ascii=False,indent=2)+'\n')
cmd=sys.argv[-1];assert cmd in ('scene','parts')
setup(M/'RW24-Motion.glb')
assert len(objs)==23
if cmd=='scene':
 cams=[]
 internal=[2,4,6]+list(range(18,24))
 def view(n,u,s,d=0.,hide=(),crop=None):
  pose(d)
  a=render(M/'renders'/(n+'.png'),u,1024,s,hide=hide,crop=crop)
  a.update(time_s=d,layout='assembly' if d!=None else 'exploded',hidden_mask_ids=list(hide))
  cams.append(a)
 view('assembly',(-.66,-1.55,1.9),18)
 view('top',(0,0,1),10)
 view('side',(.15,-1,.1),10)
 view('drive_end',(-1.4,-1.35,-1.8),14,crop=((0,0,-4),86))
 view('underside',(.35,-1,-2),10)
 view('exploded_view',(.13,-.66,2.35),15,None)
 view('open_head',(-.3,-1,2.55),15,0.,internal,((12,0,0),88))
 for name,sec in [('working',.42),('climb',1.20),('clear',1.51),('seating',1.71)]:
  view(name,(0,0,1),12,sec,internal,((26,2.9,0),54))
 view('detents',(.8,-1.4,.8),13,0.,[a for a in range(1,24) if a not in [12,13,14,15,16,17]],((0,0,-7.25),25))
 dump(M/'cameras.json',dict(views=cams,depth_mm_per_unit=.1,background=0,origin='Upper left. Pixel centres at half integers.'))
else:
 pose(0)
 for o in objs:
  if not o.name.endswith('_01'):continue
  r=items[o.name];n=r['part_ref'];i=int(n[1:3])
  u={1:(-.7,-1.5,2.1),2:(-.7,-1.45,2.3),5:(.42,-1.3,2.4),6:(-.7,-1.2,1.9),7:(.47,-1,.48),9:(1.5,-1.4,1.05),12:(.4,-1,.5)}.get(i,(.9,-1.5,1.2))
  o.location=(0,0,0);bpy.context.view_layer.update()
  cal=render(L/n/'iso.png',u,768,10,1.16,o)
  path=L/n/'part_base.json';record=json.loads(path.read_text()) if path.exists() else {}
  record['camera']=cal;dump(path,record)
