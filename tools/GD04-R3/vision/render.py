import bpy,json,math,mathutils,sys,os,numpy as np
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree
D=Path(__file__).resolve().parents[2];M=D/'machines'/'machine_003_geneva_drive'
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
def render(name,view,res,samples,margin=1.105,which=None):
 u=Vector(view).normalized()
 x=Vector((0,0,1)).cross(u).normalized() if abs(u[2])<.99999 else Vector((1,0,0))
 y=u.cross(x)
 t=Vector((0,0,0))
 tocam=np.array([list(x),list(y),list(u)],dtype=float)
 mm=[]
 for o in objs:
  o.hide_render=which!=None and o!=which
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
 if tuple(view)==(0,0,1) and which is None:
  cam.data.ortho_scale=.193
  t=Vector((.028284271,0,.030))
  cam.location=t+u*1.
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
  t,q=transform(r['translation_mm'],r['motion_group'],a or 0.)
  if a is None:t=r['exploded_translation_mm']
  o.parent=None
  o.matrix_world=mathutils.Matrix.LocRotScale(Vector(t)*.001,mathutils.Quaternion((q[3],*q[:3])) @ mathutils.Quaternion((1,0,0),-math.pi/2),Vector([.001]*3))
 bpy.context.view_layer.update()
def dump(name,content):name.write_text(json.dumps(content,ensure_ascii=False,indent=2)+'\n')
cmd=sys.argv[-1];assert cmd in ('scene','parts')
setup(M/'GD04-Motion.glb')
assert len(objs)==21
if cmd=='scene':
 cams=[]
 def view(n,u,s,d):
  pose(d)
  a=render(M/'renders'/(n+'.png'),u,1024,s)
  a.update(driver_deg=d,layout='assembled' if d!=None else 'exploded')
  cams.append(a)
 for n,u,s in [('assembled_iso',(.52,-1.5,1.64),20),('top',(0,0,1),13),('front',(0,-1,0),9),('end',(1,0,0),8),('underside',(.4,-1.3,-2.2),10)]:view(n,u,s,0)
 view('exploded_view',(.33,-1.8,1.15),16,None)
 for d in [-45,-20,20,45,90,180]:view('phase_%+04d'%d,(0,0,1),8,d)
 stack=json.loads((M/'cameras.json').read_text())
 stack['views']=cams
 dump(M/'cameras.json',stack)
else:
 pose(0)
 for o in objs:
  if not o.name.endswith('_01'):continue
  r=items[o.name];n=r['part_ref'];i=int(n[1:3])
  u={1:(.6,-1.55,2.1),5:(.5,-1.4,2.3),7:(.45,-1.35,2.6),9:(.9,-1.7,1.45)}.get(i,(.8,-1.5,1.2))
  o.location=(0,0,0);bpy.context.view_layer.update()
  cal=render(L/n/'iso.png',u,1024,8,1.16,o)
  path=L/n/'part_base.json';record=json.loads(path.read_text());record['camera']=cal;dump(path,record)
