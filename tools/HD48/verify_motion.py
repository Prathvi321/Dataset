"""Blender background check of motion and bevel clearance. Run with --factory-startup."""
import bpy,sys,json,math,numpy as np
from mathutils import Matrix,Quaternion
from mathutils.bvhtree import BVHTree
from pathlib import Path
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_006_hand_drill'
sys.path.insert(0,str(D/'tools'))
from kinematics import transform
rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
bpy.ops.wm.read_factory_settings(use_empty=True);sc=bpy.context.scene;sc.render.fps=24
bpy.ops.import_scene.gltf(filepath=str(M/'HD48-Motion.glb'),merge_vertices=False)
objects={o.name:o for o in sc.objects if o.type=='MESH'};assert len(objects)==20
last={};travel={7:0,15:0};loc=rot=0.
for f in range(73):
 sc.frame_set(f);deg=f*5.
 for r in rows:
  o=objects[r['instance_id']];h=o.matrix_world
  t,q=transform(r['translation_mm'],r['motion_group'],deg)
  loc=max(loc,max(abs(h.translation[i]*1000-t[i]) for i in range(3)))
  a=h.to_3x3().normalized()@Matrix.Rotation(math.pi/2,3,'X')
  b=Quaternion((q[3],*q[:3])).to_matrix()
  rot=max(rot,max(abs(a[i][j]-b[i][j]) for i in range(3) for j in range(3)))
  k=r['mask_id']
  if k in travel:
   ang=math.atan2(a[0][2] if k==7 else a[1][0],a[0][0])
   if k in last:travel[k]+=math.degrees(math.remainder(ang-last[k],math.tau))
   last[k]=ang
print('frames checked',loc,rot,travel,flush=True)
assert loc<.001 and rot<.00001 and abs(travel[7]-360)<.001 and abs(travel[15]+1080)<.001
sc.frame_set(0)
gears={};self_test={}
for r in rows:
 if r['part_ref'] in self_test:continue
 o=objects[r['instance_id']]
 f=[tuple(p.vertices) for p in o.data.polygons];verts=[v.co.copy() for v in o.data.vertices]
 tree=BVHTree.FromPolygons(verts,f,all_triangles=True)
 n=sum(1 for a,b in tree.overlap(tree) if a<b and set(f[a]).isdisjoint(f[b]))
 self_test[r['part_ref']]=n
 if r['mask_id'] in (7,15):
  v=np.array([list((o.matrix_world@p)*1000) for p in verts])
  gears[r['mask_id']]=(v,f)
print(self_test,flush=True)
assert not any(self_test.values())
# The tooth-pattern period is 7.5 input degrees. Rotate both meshes, without resampling.
def rotated(k,ang):
 v,f=gears[k];c=math.cos(ang);s=math.sin(ang)
 mat=np.array([[c,0,s],[0,1,0],[-s,0,c]] if k==7 else [[c,-s,0],[s,c,0],[0,0,1]])
 v=v@mat.T
 return BVHTree.FromPolygons(v.tolist(),f,all_triangles=True)
bad=[]
for i in range(121):
 a=math.radians(i/16)
 p=rotated(7,a).overlap(rotated(15,-3*a))
 if p:bad.append([i,len(p)])
wrong=rotated(7,0).overlap(rotated(15,math.pi/16))
print(bad,len(wrong),flush=True)
assert not bad and wrong
result=dict(blender=bpy.app.version_string,frames=73,instances_per_frame=20,max_abs_position_error_mm=loc,max_rotation_matrix_element_error=rot,wheel_about_Y_deg=travel[7],pinion_about_Z_deg=travel[15],nonadjacent_self_intersections=self_test,mesh_check=dict(samples=121,increment_deg=.0625,first_input_deg=0,last_input_deg=7.5,intersections=bad,scope='Full rotating wheel and pinion triangle surfaces. One repeating tooth-pair period. No load or deformation.',negative_control=dict(wheel_deg=0,extra_pinion_phase_deg=11.25,intersecting_triangle_pairs=len(wrong),valid_assembly=False)))
p=D/'validation'/'motion.json'
if not p.exists():p.write_text(json.dumps(result,indent=2)+'\n')
