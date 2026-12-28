import bpy,json,math,mathutils,sys,os,numpy as np
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree
D=Path('TC60');M=D/'machines'/'machine_005_toggle_clamp'
L=D/'parts_library';W=Path('work')
info=json.loads((M/'placements.json').read_text())
items={a['instance_id']:a for a in info}
def setup(path):
 global sc,objs,cam
 bpy.ops.wm.read_factory_settings(use_empty=True)
 sc=bpy.context.scene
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
def render(name,view,res,samples,margin=1.12,which=None):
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
 if name.name.startswith('section_') and tuple(view)==(0,-1,0):
  cam.data.ortho_scale=.236
  t=Vector((-.040,0.,.074))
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
def check():
 assert len(objs)==30 and set(o.name for o in objs)==set(items)
 result=[]
 seen={}
 for o in objs:
  d=o.data
  m=o.matrix_world
  assert abs(m.to_3x3().determinant()-1.e-9)<1e-13
  i=items[o.name]
  assert max(abs(m.translation[j]*1000-i['translation_mm'][j]) for j in range(3))<.0001
  if i['part_number'] in seen:continue
  seen[i['part_number']]=1
  p=[v.co.copy() for v in d.vertices]
  tris=[tuple(f.vertices) for f in d.polygons]
  tree=BVHTree.FromPolygons(p,tris,all_triangles=True)
  errors=[(a,b) for a,b in tree.overlap(tree) if a<b and set(tris[a]).isdisjoint(tris[b])]
  print('QA',o.name,len(errors),errors[:5],flush=True)
  result.append(dict(part_ref=i['part_ref'],triangle_count=len(tris),nonadjacent_intersections=len(errors)))
 (D/'validation'/'blender.json').write_text(json.dumps(dict(blender=bpy.app.version_string,object_count=len(objs),all_transforms_checked=True,parts=result),indent=2))

cmd=sys.argv[-1]
def save(name,data):(W/name).write_text(json.dumps(data,indent=2))
if cmd=='full':
 setup(M/'assembly_full.glb');check()
 cams=[]
 for n,u,s in [('assembled_iso',(.94,-2,.87),19),('top',(0,0,1),13),('front',(0,-1,0),9),('end',(1,0,0),8),('rear',(-.63,1.8,.48),10),('underside',(.55,-1,-1.35),9)]:
  a=render(M/'renders'/(n+'.png'),u,1024,s)
  a.update(source='assembly_full.glb',driver_deg=0)
  cams.append(a);save('cam_full.json',cams)
if cmd in ['exp','test']:
 setup(M/'assembly_exploded.glb')
 if cmd=='test':render(W/'exptest.png',(.37,-2,.78),560,2)
 else:
  a=render(M/'renders'/'exploded_view.png',(.37,-2,.78),1024,16)
  a.update(source='assembly_exploded.glb',driver_deg=None);save('cam_exp.json',[a])
if cmd=='phases':
 cams=[]
 for d in [0,4,10,20,35,50,65,75]:
  n='section_%03d'%d
  setup(M/(n+'.glb'));a=render(M/'renders'/(n+'.png'),(0,-1,0),1024,9)
  a.update(source=n+'.glb',driver_deg=d)
  cams.append(a);save('cam_phase.json',cams)
 setup(M/'section_035.glb')
 a=render(M/'renders'/'section_iso.png',(.82,-2,.78),1024,24)
 a.update(source='section_035.glb',driver_deg=35);cams.append(a);save('cam_phase.json',cams)
if cmd=='parts':
 ps=[]
 for p in sorted(L.glob('p*/model.glb')):
  setup(p)
  assert len(objs)==1
  i=int(p.parent.name[1:3])
  view={1:(.6,-1.55,2.1),5:(1,-1.5,.55),7:(.58,-1.6,.7),9:(.9,-1.7,1.45)}.get(i,(.93,-1.6,.97))
  x=render(p.parent/'iso.png',view,1024,8,1.16);x['part_ref']=p.parent.name;ps.append(x)
  save('cam_parts.json',ps)
