"""Standalone STEP import and sampled moving-assembly test. Run from HT02 root."""
import cadquery as c
import json, math, multiprocessing as mp
from pathlib import Path as P
import sys,os
root=P(sys.argv[1])
def check(path):
 s=c.importers.importStep(str(path/'model.step')).val()
 return dict(part_ref=path.name,valid=s.isValid(),solids=len(s.Solids()),mm3=s.Volume(),center_mm=list(s.Center().toTuple()))
def sweep(meta):
 data=json.loads(meta.read_text())
 parts=[json.loads(line) for line in (meta.parent/'instances.jsonl').read_text().splitlines()]
 motions=data['motions']
 shapes=[]
 if not motions or len(parts)<2:return
 for obj in parts:
  shape=c.importers.importStep(str(root/'parts_library'/obj['part_ref']/'model.step')).val()
  shapes.append(shape.translate(tuple(obj['translation_mm'])))
 sample=[]
 for w in (.25,.5,.75,1):
  now=[];tested=0;maximum=0;offenders=[]
  for s,obj in zip(shapes,parts):
   if obj['motion_group'] in motions:
    d=motions[obj['motion_group']];p=d['pivot_mm']
    s=s.rotate(tuple(p),tuple(a+b for a,b in zip(p,d['axis'])),d['angle_deg']*w).translate(tuple(a*w for a in d['translation_mm']))
   now.append(s)
  for i,a in enumerate(now):
   for j,b in enumerate(now[:i]):
    if parts[i]['motion_group']==parts[j]['motion_group']:continue
    tested+=1
    r=a.BoundingBox();q=b.BoundingBox()
    if any(min(getattr(r,axis+'max'),getattr(q,axis+'max'))-max(getattr(r,axis+'min'),getattr(q,axis+'min'))<=1.e-6 for axis in 'xyz'):continue
    overlap=abs(a.intersect(b).Volume())
    maximum=max(maximum,overlap)
    if overlap>1.e-5:offenders.append([i+1,j+1,overlap])
  sample.append(dict(motion_fraction=w,pairs_checked=tested,max_intersection_mm3=maximum,exceedances=offenders))
 return dict(tool_id=data['tool_id'],samples=sample)
if __name__=='__main__':
 with mp.get_context('fork').Pool(int(os.getenv('JOBS','4'))) as p:
  if sys.argv[2]=='parts':
   items=sorted((root/'parts_library').glob((sys.argv[3] if len(sys.argv)>3 else '*')+'/model.step'))
   for q in p.imap(check,[k.parent for k in items]):print(json.dumps(q),flush=True)
  else:
   for x in p.imap(sweep,sorted(root.glob('machines/*/machine_metadata.json'))):
    if x:print(json.dumps(x),flush=True)
