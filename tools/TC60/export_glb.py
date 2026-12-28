"""Export the 17 parts, static assembly views and continuous motion.
Usage: python tools/export_glb.py /path/to/TC60 /path/to/new_output
Input may be a fresh build_cad.py result. Requires CadQuery 2.7 and NumPy.
Use a new output directory. This script leaves the source data unchanged.
"""
from pathlib import Path
import sys,json,numpy as np,math,struct,cadquery as cq
if len(sys.argv)!=3:
    raise SystemExit("Usage: python export_glb.py INPUT_TC60 NEW_OUTPUT_DIRECTORY")
src=Path(sys.argv[1]).resolve()
D=Path(sys.argv[2]).resolve()
M=D/'machines'/'machine_005_toggle_clamp'
L=D/'parts_library'
items=json.loads((src/'machines'/M.name/'placements.json').read_text())
D.mkdir(parents=True,exist_ok=True)
M.mkdir(parents=True,exist_ok=True)
def seq(a):return np.round(np.asarray(a,dtype=float),7).tolist()
def ref(i):return next(a['part_ref'] for a in items if a['part_number']==i)
def uid(i,k=1):return f'{ref(i)}_{k:02d}'

from kinematics import transform,phases,drive,pivots
def mat(i):
 h=next(a['finish'] for a in items if a['part_number']==i)
 return ('Finish '+h,h,.05 if i in (5,13) else .42 if i in (1,4,6) else .66,.47 if i in (5,13) else .32)
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Tool
from OCP.TopAbs import TopAbs_Orientation
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
def sample(s,d,a):
 BRepTools.Clean_s(s.wrapped)
 BRepMesh_IncrementalMesh(s.wrapped,d,False,a,False)
 v=[];f=[]
 for face in s.Faces():
  pos=TopLoc_Location(); tr=BRep_Tool.Triangulation_s(face.wrapped,pos)
  assert tr
  shift=len(v)-1;tra=pos.Transformation()
  v.extend(tr.Node(j+1).Transformed(tra).Coord() for j in range(tr.NbNodes()))
  rev=face.wrapped.Orientation()==TopAbs_Orientation.TopAbs_REVERSED
  for j in range(tr.NbTriangles()):
   x,y,z=tr.Triangle(j+1).Get()
   f.append((x+shift,z+shift,y+shift) if rev else (x+shift,y+shift,z+shift))
 return np.array(v),np.array(f)
def get(i,section=False):
 shape=cq.importers.importStep(str(src/'machines'/M.name/'section_display.step' if section else src/'parts_library'/ref(i)/'model.step')).solids().vals()
 assert len(shape)==1 and shape[0].isValid()
 v,f=sample(shape[0],.007,.09) if i==5 else sample(shape[0],.003,.065 if i==13 else .04)
 print(ref(i),len(f),'triangles',flush=True)
 vv,idx,inv=np.unique(np.round(v,6),axis=0,return_index=True,return_inverse=True)
 v=(v[idx]).astype('<f4')
 f=inv.ravel()[f]
 f=f.astype('<u2' if len(v)<65535 else '<u4')
 return v,f
def lin(n):
 x=int(n,16)/255
 return round(x/12.92 if x<=.04045 else ((x+.055)/1.055)**2.4,7)
def write(path,geom,items,mode,angle=0.):
 single=mode=='single'
 name=ref(items[0]['part_number']) if single else M.name
 if mode=='exploded':name+='_exploded'
 R={'name':name+'_frame','rotation':[-math.sqrt(.5),0,0,math.sqrt(.5)],'scale':[.001]*3,'children':list(range(1,len(items)+1)),'extras':{'source_units':'mm','source_up':'+Z','purpose':'Map millimetres and Z-up to glTF metres and Y-up.'}}
 src={'asset':{'version':'2.0','generator':'TC60 release 1.0','extras':{'variant':mode,'cad_up_axis':'Z','cad_length_unit':'mm','normal_mode':'flat by triangle winding'}},'scene':0,'scenes':[{'name':name,'nodes':[0]}],'nodes':[R],'meshes':[],'accessors':[],'materials':[],'bufferViews':[]}
 buf=bytearray()
 def acc(arr,idx=False):
  while len(buf)%4:buf.append(0)
  bt=arr.tobytes();obj={'buffer':0,'byteOffset':len(buf),'byteLength':len(bt),'target':34963 if idx else 34962}
  buf.extend(bt);k=len(src['bufferViews']);src['bufferViews'].append(obj)
  info={'bufferView':k,'componentType':(5123 if arr.dtype.itemsize==2 else 5125) if idx else 5126,'count':arr.size if idx else len(arr),'type':'SCALAR' if idx else 'VEC3'}
  if not idx:info.update(min=arr.min(0).tolist(),max=arr.max(0).tolist())
  src['accessors'].append(info)
  return k
 meshidx={};materials=[]
 for a in items:
  i=a['part_number'];n=ref(i)
  if i not in meshidx:
   v,f=geom[i]
   matl=mat(i)
   if matl not in materials:
    materials.append(matl)
    na,sw,met,rough=matl
    src['materials'].append({'name':na,'pbrMetallicRoughness':{'baseColorFactor':[lin(sw[j:j+2]) for j in [0,2,4]]+[1],'metallicFactor':met,'roughnessFactor':rough}})
   meshidx[i]=len(src['meshes'])
   src['meshes'].append({'name':n,'primitives':[{'attributes':{'POSITION':acc(v)},'indices':acc(f,True),'material':materials.index(matl),'mode':4}],'extras':{'part_number':i,'part_ref':n}})
  if single:node={'name':n,'mesh':0,'extras':{'part_number':i,'part_ref':n}}
  else:
   node={'name':a['instance_id'],'mesh':meshidx[i],'extras':{k:a[k] for k in ['part_ref','part_number','instance_id','mask_id','motion_group']},'translation':a['exploded_translation_mm' if mode=='exploded' else 'translation_mm'],'rotation':a['rotation_xyzw']}
  if angle:
   node['translation'],node['rotation']=transform(node['translation'],a['motion_group'],angle,a['rotation_xyzw'])
   src['asset']['extras']['driver_deg']=angle
  src['nodes'].append(node)
 while len(buf)%4:buf.append(0)
 src['buffers']=[{'byteLength':len(buf)}]
 h=json.dumps(src,separators=(',',':'),allow_nan=False).encode()
 h+=b' '*(-len(h)%4)
 path.write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4e4f534a)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
if __name__=='__main__':
 geom={i:get(i) for i in range(1,18)}
 items=list(items)
 for a in items:
  if a['copy']==1:
   path=L/a['part_ref'];path.mkdir(exist_ok=True,parents=True)
   write(path/'model.glb',geom,[a],'single')
 write(M/'assembly_full.glb',geom,items,'assembled')
 write(M/'assembly_exploded.glb',geom,items,'exploded')


 section=dict(geom);section[1]=get(1,True)
 for deg in phases:
  write(M/('section_%03d.glb'%deg),section,items,'section',deg)
def animate(input_file,name):
 b=(M/input_file).read_bytes()
 l=struct.unpack_from('<I',b,12)[0]
 doc=json.loads(b[20:20+l]);buf=bytearray(b[28+l:])
 def acc(a,path):
  data=np.asarray(a,dtype='<f4')
  doc['bufferViews'].append(dict(buffer=0,byteOffset=len(buf),byteLength=data.nbytes))
  buf.extend(data.tobytes())
  d=dict(componentType=5126,bufferView=len(doc['bufferViews'])-1,type=path,count=len(a))
  if path=='SCALAR':d.update(min=[0],max=[6])
  doc['accessors'].append(d)
  return len(doc['accessors'])-1
 ns=doc['nodes']
 
 time=np.linspace(0,6,1441);angles=[drive(t) for t in time]
 t=acc(time,'SCALAR')
 clip=dict(name='Open and return to the over-centre stop',channels=[],samplers=[])
 for group in ['handle','arm','link']:
  base=[pivots[group][0],0,pivots[group][1]]
  members=[k for k,n in enumerate(ns) if n.get('extras',{}).get('motion_group')==group]
  pivot=len(ns)
  for k in members:
   ns[0]['children'].remove(k)
   ns[k]['translation']=[v-w for v,w in zip(ns[k]['translation'],base)]
  ns.append(dict(name=group+'_pivot',children=members,translation=base))
  ns[0]['children'].append(pivot)
  poses=[transform(base,group,a) for a in angles]
  for ch,typ,ix in [('rotation','VEC4',1),('translation','VEC3',0)]:
   if ch=='translation' and group!='link':continue
   out=acc([p[ix] for p in poses],typ)
   clip['channels'].append(dict(sampler=len(clip['samplers']),target=dict(node=pivot,path=ch)))
   clip['samplers'].append(dict(input=t,output=out,interpolation='LINEAR'))
 doc['animations']=[clip];doc['buffers'][0]['byteLength']=len(buf)
 doc['asset']['extras']['variant']=name
 doc['scenes'][0]['name']=name
 h=json.dumps(doc,separators=(',',':'),allow_nan=False).encode();h+=b' '*(-len(h)%4)
 (M/name).write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4e4f534a)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
animate('assembly_full.glb','TC60-Motion.glb')
animate('section_000.glb','TC60-Cutaway.glb')
