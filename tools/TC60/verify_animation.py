"""Run under Blender in background with --factory-startup --python-exit-code 1."""
import bpy,sys,json,math
from mathutils import Quaternion,Matrix
from pathlib import Path
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_005_toggle_clamp'
sys.path.insert(0,str(D/'tools'))
from kinematics import transform,drive
rows=json.loads((M/'placements.json').read_text())
reports=[]
for fn in ['TC60-Motion.glb','TC60-Cutaway.glb']:
 bpy.ops.wm.read_factory_settings(use_empty=True)
 s=bpy.context.scene;s.render.fps=24
 bpy.ops.import_scene.gltf(filepath=str(M/fn))
 objs={o.name:o for o in s.objects if o.type=='MESH'}
 assert len(objs)==30
 loc=ro=accum=0.;last=None
 for k in range(145):
  s.frame_set(k);a=drive(k/24)
  for r in rows:
   obj=objs[r['instance_id']];H=obj.matrix_world
   pt,q=transform(r['translation_mm'],r['motion_group'],a,r['rotation_xyzw'])
   loc=max(loc,max(abs(H.translation[i]*1000-pt[i]) for i in range(3)))
   mat=H.to_3x3().normalized() @ Matrix.Rotation(math.pi/2,3,'X') # importer converts local mesh coordinates to Z-up
   expected=Quaternion((q[3],*q[:3])).to_matrix()
   ro=max(ro,max(abs(mat[i][j]-expected[i][j]) for i in range(3) for j in range(3)))
   if r['part_number']==5:
    th=math.atan2(mat[0][2],mat[0][0])
    if last!=None:accum+=abs(math.remainder(th-last,math.tau))
    last=th
 rep=dict(file=fn,blender=bpy.app.version_string,frames_checked=145,instances_per_frame=30,max_position_error_mm=loc,max_rotation_matrix_entry_error=ro,handle_path_deg=math.degrees(accum),duration_s=6)
 print(rep,flush=True)
 assert abs(accum-math.radians(150))<1e-4 and ro<.0001 and loc<.005
 reports.append(rep)
p=D/'validation'/'animation.json'
if not p.exists():p.write_text(json.dumps(reports,indent=2)+'\n')
