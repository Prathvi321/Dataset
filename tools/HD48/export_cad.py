"""Optional files. From HD48 run python tools/export_cad.py ../derived --assembly --parts"""
from pathlib import Path
import argparse,json
import cadquery as cq
from export_glb import items,mat,L,M,write
from verify_geometry import read
def assembly(dest):
 path=dest/'HD48-Assembly.step'
 if path.exists():raise FileExistsError(path)
 a=cq.Assembly(name='HD48');models={}
 for r in items:
  n=r['part_ref']
  if n not in models:models[n]=cq.importers.importStep(str(L/n/'model.step')).solids().val()
  s=models[n].translate(tuple(r['translation_mm']))
  h=mat(int(n[1:3]))[1]
  a.add(s,name=r['instance_id'],color=cq.Color(*[int(h[k:k+2],16)/255 for k in (0,2,4)]))
 a.export(str(path))
def parts(dest):
 _,mesh=read(M/'HD48-Motion.glb')
 for r in items:
  if not r['instance_id'].endswith('_01'):continue
  n=r['part_ref'];p=dest/(n+'.glb')
  if p.exists():raise FileExistsError(p)
  write(p,{int(n[1:3]):mesh[n]},[r],True)
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('directory',type=Path);p.add_argument('--assembly',action='store_true');p.add_argument('--parts',action='store_true')
 a=p.parse_args()
 if not a.parts and not a.assembly:p.error('Specify --assembly, --parts or both.')
 a.directory.mkdir(exist_ok=True,parents=True)
 if a.assembly:assembly(a.directory)
 if a.parts:parts(a.directory)
