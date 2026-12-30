"""Run from Blender using --background --factory-startup --python-exit-code 1 --python."""
import bpy,sys,json,math
from pathlib import Path
from mathutils import Matrix,Vector,Quaternion
from mathutils.bvhtree import BVHTree
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_007_ratchet_wrench_head'
sys.path.insert(0,str(D/'tools'))
from kinematics import transform
rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene;sc.render.fps=30;sc.frame_set(0)
bpy.ops.import_scene.gltf(filepath=str(M/'RW24-Motion.glb'),merge_vertices=False)
objs={o.name:o for o in sc.objects if o.type=='MESH'}
assert set(objs)=={r['instance_id'] for r in rows}
err={};loc=0;rot=0;angles=[]
for k in range(241):
 sc.frame_set(k)
 for r in rows:
  n=r['part_ref'];obj=objs[r['instance_id']];H=obj.matrix_world
  pos,q,s=transform(r['translation_mm'],r['motion_group'],k/30)
  loc=max(loc,max(abs(H.translation[i]*1000-pos[i]) for i in range(3)))
  target=Quaternion((q[3],*q[:3])).to_matrix()@Matrix.Diagonal(Vector(s))
  mat=H.to_3x3()@Matrix.Rotation(math.pi/2,3,'X')
  rot=max(rot,max(abs(mat[i][j]*1000-target[i][j]) for i in range(3) for j in range(3)))
  if r['mask_id']==7:angles.append(math.degrees(math.atan2(mat[1][0],mat[0][0])))
  if n in err:continue
  d=obj.data;tris=[tuple(f.vertices) for f in d.polygons]
  tree=BVHTree.FromPolygons([v.co.copy() for v in d.vertices],tris,all_triangles=True)
  err[n]=sum(1 for a,b in tree.overlap(tree) if a<b and set(tris[a]).isdisjoint(tris[b]))
rep=dict(blender=bpy.app.version_string,frames=241,instances_per_frame=len(rows),max_position_component_error_mm=loc,max_scaled_basis_component_error=rot,output_deg_at_cycle_boundaries=angles[::60],max_output_drift_during_return_deg=max(max(angles[k+24:k+61])-min(angles[k+24:k+61]) for k in range(0,240,60)),nonadjacent_self_intersections=err)
print(rep,flush=True)
assert loc<.002 and rot<.00005 and not any(err.values())
assert abs(angles[-1]-60)<.0001 and rep['max_output_drift_during_return_deg']<.0001
p=D/'validation'/'animation.json'
if not p.exists():p.write_text(json.dumps(rep,indent=2)+'\n')
