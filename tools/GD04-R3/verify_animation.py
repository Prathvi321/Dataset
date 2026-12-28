"""blender -b --factory-startup --python-exit-code 1 --python tools/verify_animation.py"""
import bpy,sys,json,math
from pathlib import Path
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_003_geneva_drive'
sys.path.insert(0,str(D/'tools'))
from kinematics import state,transform
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.fps=24
bpy.ops.import_scene.gltf(filepath=str(M/'GD04-Motion.glb'))
rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
objs={o.name:o for o in s.objects if o.type=='MESH'}
assert len(objs)==21
loc=0.;ro=0.;accum=0.;last=None
for k in range(289):
 s.frame_set(k);a=-90+5*k
 for r in rows:
  obj=objs[r['instance_id']];H=obj.matrix_world
  pt,q=transform(r['translation_mm'],r['motion_group'],a)
  loc=max(loc,max(abs(H.translation[i]*1000-pt[i]) for i in range(3)))
  mat=H.to_3x3().normalized()
  th=math.atan2(mat[1][0],mat[0][0])
  ref=math.atan2(2*q[2]*q[3],1-2*q[2]**2)
  ro=max(ro,abs(math.remainder(th-ref,math.tau)))
  if r['mask_id']==8:
   if last!=None:accum+=math.remainder(th-last,math.tau)
   last=th
from mathutils.bvhtree import BVHTree
err={}
for r in rows:
 n=r['part_ref']
 if n in err:continue
 d=objs[r['instance_id']].data
 tris=[tuple(f.vertices) for f in d.polygons]
 tree=BVHTree.FromPolygons([v.co.copy() for v in d.vertices],tris,all_triangles=True)
 err[n]=sum(1 for a,b in tree.overlap(tree) if a<b and set(tris[a]).isdisjoint(tris[b]))
assert not any(err.values())
rep=dict(nonadjacent_self_intersections=err,blender=bpy.app.version_string,frames_checked=289,instances_per_frame=21,max_position_error_mm=loc,max_orientation_error_rad=ro,output_total_deg=math.degrees(accum),duration_s=12)
print(rep,flush=True)
assert abs(accum+math.tau)<1e-4 and ro<.0001 and loc<.005
p=D/'validation'/'animation.json'
if not p.exists():p.write_text(json.dumps(rep,indent=2)+'\n')
