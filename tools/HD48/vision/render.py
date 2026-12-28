import bpy,json,math,mathutils,sys,os,numpy as np
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree
D=Path(__file__).resolve().parents[2];M=D/'machines'/'machine_006_hand_drill'
L=D/'parts_library'
info=list(map(json.loads,(M/"instances.jsonl").read_text().splitlines()))
items={a['instance_id']:a for a in info}
def setup(path):
 global sc,objs,cam
 bpy.ops.wm.read_factory_settings(use_empty=True)
 sc=bpy.context.scene;sc.render.fps=24;sc.frame_set(0);bpy.context.view_layer.update()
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
def render(name,view,res,samples,margin=1.12,which=None,crop=None):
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
 if crop:
  cam.data.ortho_scale=crop[1]*.001
  t=Vector(crop[0])*.001
  cam.location=t+u*1.6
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
def dump(p,a):p.write_text(json.dumps(a,indent=2)+'\n')
setup(M/'HD48-Motion.glb')
assert len(objs)==20 and all(max(abs(o.matrix_world.translation[j]*1000-items[o.name]['translation_mm'][j]) for j in range(3))<.001 for o in objs)
cmd=sys.argv[-1]
if cmd=='scene':
 views=[]
 for n,u,s,crop in [('assembly',(1.1,-2,.77),24,None),('front',(0,-1,0),10,None),('rear',(-1.1,1.8,.52),13,None),('side',(1,0,0),10,None),('underside',(-.66,-.81,-1.35),11,None),('top',(.35,-.38,1.4),10,None),('mesh_detail',(1.25,.5,-.3),15,((0,-11,-45),83)),('chuck_detail',(.9,-1.95,-.68),14,((0,0,-120),110))]:
  a=render(M/'renders'/(n+'.png'),u,1024,s,crop=crop)
  a.update(layout='assembled',driver_deg=0)
  views.append(a)
 coords=[(-132,0,-60),(-132,0,90),(-77,0,128),(-78,0,63),(-80,0,-3),(-80,0,-58),(0,0,68),(-14,0,-24),(-79,0,-108),(47,0,-16),(93,0,-19),(144,0,92),(83,0,65),(83,0,104),(-22,0,-87),(25,0,-86),(63,0,-88),(99,0,-87),(143,0,-91),(143,0,-3)]
 for o in objs:
  o.animation_data_clear();h=o.matrix_world.copy();h.translation=Vector(coords[items[o.name]['mask_id']-1])*.001;o.matrix_world=h
 bpy.context.view_layer.update()
 for o in objs:assert (o.matrix_world.translation*1000-Vector(coords[items[o.name]['mask_id']-1])).length<.001
 a=render(M/'renders'/'inventory.png',(.39,-2,.84),1024,17)
 a.update(layout='inventory',driver_deg=None,centre_mm_by_mask_id_from_1=coords)
 views.append(a);dump(M/'cameras.json',dict(views=views,depth_mm_per_unit=.1,background=0,origin='Upper left. Pixel centres at half integers.'))
if cmd=='parts':
 for o in objs:
  r=items[o.name];ref=r['part_ref'];i=int(ref[1:3])
  if not o.name.endswith('_01'):continue
  direction={1:(1.3,-1.7,.9),3:(1,-1,1.72),7:(.88,1.7,.78),8:(1,-1.4,.8),14:(1,-1.4,1.6),17:(.75,-1,-1.25),18:(1,-1,-1.25),19:(1,-2,-.7)}.get(i,(1,-1.6,.7))
  a=render(L/ref/'iso.png',direction,640,10,1.13,o)
  for v in ('camera_position_mm','target_mm'):a[v]=(np.asarray(a[v])-r['translation_mm']).tolist()
  lib=L/ref/'part_base.json'
  entry=json.loads(lib.read_text())
  entry['portrait']=a
  dump(lib,entry)
