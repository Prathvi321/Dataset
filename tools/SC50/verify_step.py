"""Check original STEP files and all reference placements. CadQuery + NumPy."""
import cadquery as cq, numpy as np,json,itertools
from pathlib import Path
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_004_piston_crank';Q=D/'validation'
rows=json.loads((M/'placements.json').read_text())
def read(f):
 a=cq.importers.importStep(str(f)).solids().vals()
 assert a and all(s.isValid() for s in a)
 return a
def bb(s):
 b=Bnd_Box();BRepBndLib.AddOptimal_s(s.wrapped,b,False,False)
 return np.array(b.Get()).reshape(2,3)
def details(s):
 g=GProp_GProps();BRepGProp.VolumeProperties_s(s.wrapped,g)
 q=g.MatrixOfInertia()
 return dict(volume_mm3=g.Mass(),centroid_mm=list(g.CentreOfMass().Coord()),inertia_at_centroid_mm5=[[q.Value(i,j) for j in (1,2,3)] for i in (1,2,3)])
def output(n,data):
 p=Q/n
 if not p.exists():p.write_text(json.dumps(data,indent=2)+'\n')
def compare_shapes(s1,s2):
 assert np.max(np.abs(bb(s1)-bb(s2)))<1.e-5
 assert abs(s1.Volume()-s2.Volume())<1.e-4
 assert (s1.Center()-s2.Center()).Length<1.e-5
def check():
 A=read(M/'assembly_full.step');assert len(A)==len(rows)==28
 reference={};stats=[];E=[]
 for s,r in zip(A,rows):
  n=r['part_ref'];iid=r['instance_id']
  if n not in reference:
   ref,=read(D/'parts_library'/n/'model.step')
   assert np.abs(bb(ref).mean(0)).max()<1.e-5
   reference[n]=ref
  ref=reference[n]
  if r["rotation_xyzw"][0]:ref=ref.rotate((0,0,0),(1,0,0),180)
  inst,=read(M/r['in_place_step'])
  compare_shapes(s,inst);compare_shapes(s,ref.translate(tuple(r['translation_mm'])))
  stats.append(dict(instance_id=iid,valid_solid=True,bbox_mm=bb(s).tolist(),**details(s)))
  E.append(ref.translate(tuple(r['exploded_translation_mm'])))
 assert len(reference)==17
 cut,=read(M/'section_display.step')
 assert cut.Volume()<reference['p03_finned_cylinder'].Volume()
 output('step.json',stats)
 print('Reimported 47 files, including the section display. Matched 28 valid solids to 17 library models.',flush=True)
 results={}
 for mode,shapes in [('full',A),('exploded',E)]:
  bounds=[bb(s) for s in shapes];tested=0;bad=[];peak=0
  for i,j in itertools.combinations(range(len(shapes)),2):
   a,b=bounds[i],bounds[j]
   if (np.minimum(a[1],b[1])-np.maximum(a[0],b[0])).min()<1e-7:continue
   tested+=1;v=abs(shapes[i].intersect(shapes[j]).Volume());peak=max(v,peak)
   if v>1e-5:bad.append([rows[i]['instance_id'],rows[j]['instance_id'],v])
  results[mode]=dict(pairs_screened=378,solid_booleans=tested,threshold_mm3=1e-5,peak_common_mm3=peak,interferences=bad)
  print(mode,results[mode],flush=True)
  assert not bad
 output('interference.json',results)
if __name__=='__main__':check()
