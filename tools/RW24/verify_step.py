"""Check original STEP files and all reference placements. CadQuery + NumPy."""
import sys,cadquery as cq, numpy as np,json,itertools
from pathlib import Path
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_007_ratchet_wrench_head';Q=D/'validation'
rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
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
 A=[];E=[];reference={};stats={}
 for r in rows:
  n=r['part_ref']
  if n not in reference:
   ref,=read(D/'parts_library'/n/'model.step')
   assert np.abs(bb(ref).mean(0)).max()<1.e-5
   reference[n]=ref
   size=np.diff(bb(ref),axis=0).ravel()
   if n.endswith('_spring'):
    # The bounding box may include untrimmed B-spline ranges. Measure the two axial seats.
    ends=sorted(f.Center().x for f in ref.Faces() if f.geomType()=='PLANE' and abs(f.normalAt().x)>.99999)
    assert len(ends)==2 and abs(sum(ends))<1e-5
    size[0]=ends[1]-ends[0]
   stats[n]=dict(size_mm=size.tolist(),**details(ref))
  A.append(reference[n].translate(tuple(r['translation_mm'])))
  E.append(reference[n].translate(tuple(r['exploded_translation_mm'])))
 assert len(reference)==13 and len(A)==23
 if len(sys.argv)==2:
  external=read(sys.argv[1]);assert len(external)==23
  for a,b in zip(A,external):compare_shapes(a,b)
  print('Assembly STEP matches all 23 instances.')
 output('solid_properties.json',stats)
 saved=json.loads((Q/'solid_properties.json').read_text())
 for n in stats:
  for k in stats[n]:assert np.allclose(stats[n][k],saved[n][k],atol=1e-5)
 results={}
 for mode,shapes in [('full',A),('exploded',E)]:
  bounds=[bb(s) for s in shapes];tested=0;bad=[];peak=0
  for i,j in itertools.combinations(range(len(shapes)),2):
   a,b=bounds[i],bounds[j]
   if (np.minimum(a[1],b[1])-np.maximum(a[0],b[0])).min()<1e-7:continue
   tested+=1;v=abs(shapes[i].intersect(shapes[j]).Volume());peak=max(v,peak)
   if v>1e-5:bad.append([rows[i]['instance_id'],rows[j]['instance_id'],v])
  results[mode]=dict(pairs_screened=253,solid_booleans=tested,threshold_mm3=1e-5,peak_common_mm3=peak,interferences=bad)
  print(mode,results[mode],flush=True)
  assert not bad
 output('interference.json',results)
if __name__=='__main__':check()
