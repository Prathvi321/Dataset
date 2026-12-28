"""Generate orthographic SVG linework in mm. CadQuery 2.7 + OCP. One projection per file."""
from pathlib import Path
import json, cadquery as cq
from OCP.gp import gp_Ax2,gp_Pnt,gp_Dir
from OCP.HLRBRep import HLRBRep_Algo,HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.BRepLib import BRepLib
D=Path(__file__).resolve().parents[1]
views={'front':((0,-1,0),(1,0,0),0,2),'top':((0,0,1),(1,0,0),0,1),'right':((1,0,0),(0,1,0),1,2)}
for p in sorted((D/'parts_library').glob('*/model.step')):
 s=cq.importers.importStep(str(p)).val()
 dims=json.loads((p.parent/'part_base.json').read_text())['cad_size_xyz_mm']
 for name,(normal,right,j,k) in views.items():
  algo=HLRBRep_Algo();algo.Add(s.wrapped)
  algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(),gp_Dir(*normal),gp_Dir(*right))))
  algo.Update();algo.Hide()
  res=HLRBRep_HLRToShape(algo)
  w,h=dims[j],dims[k];pad=max(w,h)*.06
  out=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w+2*pad}mm" height="{h+2*pad}mm" viewBox="{-w/2-pad} {-h/2-pad} {w+2*pad} {h+2*pad}">',f'<title>{p.parent.name} | {name} | millimetres</title>']
  for kind,group in [('hidden',[res.HCompound(),res.OutLineHCompound()]),('visible',[res.VCompound(),res.Rg1LineVCompound(),res.OutLineVCompound()])]:
   st=max(w,h)/370
   opt=f'stroke="#829EA8" stroke-width="{st*.6}" stroke-dasharray="{st*4} {st*3}"' if kind=='hidden' else f'stroke="#153146" stroke-width="{st}"'
   out.append(f'<g id="{kind}" fill="none" {opt}>')
   for sh in group:
    if sh.IsNull():continue
    BRepLib.BuildCurves3d_s(sh,1e-6)
    for ed in cq.Shape(sh).Edges():
     if ed.Length()<1e-6:continue
     pts,_=ed.sample(.008)
     if ed.IsClosed():pts=list(pts)+[pts[0]]
     coordinates=' '.join(f'{q.x:.5f},{-q.y:.5f}' for q in pts)
     out.append(f'<polyline points="{coordinates}"/>')
   out.append('</g>')
  out.append('</svg>')
  path=p.parent/(name+'.svg')
  if not path.exists():path.write_text('\n'.join(out))
  print(path,len(out),flush=True)
