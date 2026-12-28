"""Read each unique solid once. Check placement, interference and optionally a generated assembly."""
from pathlib import Path
import sys,json,itertools,numpy as np,cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
D=Path(__file__).resolve().parents[1];M=D/'machines'/'machine_006_hand_drill';Q=D/'validation'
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
def run():
 solids={};stats={};bodies=[]
 for row in rows:
  n=row['part_ref']
  if n not in solids:
   s,=read(D/'parts_library'/n/'model.step')
   assert np.max(abs(bb(s).mean(0)))<.0001,(n,bb(s))
   solids[n]=s;stats[n]=dict(**details(s),size_mm=np.diff(bb(s),axis=0).ravel().tolist())
  bodies.append(solids[n].translate(tuple(row['translation_mm'])))
 assert len(solids)==19 and len(bodies)==20
 props=Q/'solid_properties.json'
 if not props.exists():props.write_text(json.dumps(stats,indent=2)+'\n')
 else:
  src=json.loads(props.read_text())
  for n in stats:
   for key in stats[n]:assert np.allclose(stats[n][key],src[n][key],atol=1e-4)
 boxes=[bb(s) for s in bodies]
 if len(sys.argv)==2:
  out=read(sys.argv[1]);assert len(out)==len(bodies)
  for i,(s,t) in enumerate(zip(out,bodies)):
   assert np.max(abs(bb(s)-boxes[i]))<.0001 and abs(s.Volume()-t.Volume())<.0005
  print('20 installed solids checked against temporary STEP assembly.',flush=True)
 bad=[];count=0;largest=0
 for i,j in itertools.combinations(range(20),2):
  lo,hi=boxes[i],boxes[j]
  if (np.minimum(lo[1],hi[1])-np.maximum(lo[0],hi[0])).min()<1e-6:continue
  count+=1
  print(i+1,j+1,flush=True,end=' ')
  vol=abs(bodies[i].intersect(bodies[j]).Volume());print(vol,flush=True)
  largest=max(largest,vol)
  if vol>1e-5:bad.append([i+1,j+1,vol])
 print('Overlaps',bad,flush=True)
 assert not bad
 path=Q/'interference.json'
 if not path.exists():path.write_text(json.dumps(dict(input_deg=0,valid_designs=len(stats),installed=len(bodies),bounds_mm=np.array([np.min(boxes,axis=0)[0],np.max(boxes,axis=0)[1]]).tolist(),pairs=190,candidate_booleans=count,peak_volume_mm3=largest,threshold_mm3=1e-5,interferences=bad),indent=2)+'\n')
if __name__=='__main__':run()
