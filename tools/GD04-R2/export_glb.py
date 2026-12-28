"""Export the 14 parts, static assembly views and continuous motion.
Usage: python tools/export_glb.py /path/to/GD04-R2 /path/to/new_output
Input may be a fresh build_cad.py result. Requires CadQuery 2.7 and NumPy.
Use a new output directory. This script leaves the source data unchanged.
"""
from pathlib import Path
import sys,json,numpy as np,math,struct,cadquery as cq
if len(sys.argv)!=3:
    raise SystemExit("Usage: python export_glb.py INPUT_GD04-R2 NEW_OUTPUT_DIRECTORY")
src=Path(sys.argv[1]).resolve()
D=Path(sys.argv[2]).resolve()
M=D/'machines'/'machine_003_geneva_drive'
L=D/'parts_library'
items=json.loads((src/'machines'/M.name/'placements.json').read_text())
D.mkdir(parents=True,exist_ok=True)
M.mkdir(parents=True,exist_ok=True)
def seq(a):return np.round(np.asarray(a,dtype=float),7).tolist()
def ref(i):return next(a['part_ref'] for a in items if a['part_number']==i)
def uid(i,k=1):return f'{ref(i)}_{k:02d}'

from kinematics import transform,wheel_angle_rad,C
def mat(i):
 h=next(a['finish'] for a in items if a['part_number']==i)
 return ('Finish '+h,h,.38 if i in [1,5,7] else .68,.34 if i!=1 else .43)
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
 BRepMesh_IncrementalMesh(s.wrapped,d,False,a,True)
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
def get(i):
 shape=cq.importers.importStep(str(src/'parts_library'/ref(i)/'model.step')).solids().vals()
 assert len(shape)==1 and shape[0].isValid()
 v,f=sample(shape[0],.0015 if i in (4,5,6) else .003,.035 if i in (4,5) else .045)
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
 src={'asset':{'version':'2.0','generator':'GD04 revision 2','extras':{'variant':mode,'cad_up_axis':'Z','cad_length_unit':'mm','normal_mode':'flat by triangle winding'}},'scene':0,'scenes':[{'name':name,'nodes':[0]}],'nodes':[R],'meshes':[],'accessors':[],'materials':[],'bufferViews':[]}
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
   node['translation'],node['rotation']=transform(node['translation'],a['motion_group'],angle)
   src['asset']['extras']['driver_deg']=angle
  src['nodes'].append(node)
 while len(buf)%4:buf.append(0)
 src['buffers']=[{'byteLength':len(buf)}]
 h=json.dumps(src,separators=(',',':'),allow_nan=False).encode()
 h+=b' '*(-len(h)%4)
 path.write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4e4f534a)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
if __name__=='__main__':
 geom={i:get(i) for i in range(1,15)}
 items=list(items)
 for a in items:
  if a['copy']==1:
   path=L/a['part_ref'];path.mkdir(exist_ok=True,parents=True)
   write(path/'model.glb',geom,[a],'single')
 write(M/'assembly_full.glb',geom,items,'assembled')
 write(M/'assembly_exploded.glb',geom,items,'exploded')

 for deg in [-45,-20,20,45,90,180]:
  write(M/('phase_%+04d.glb'%deg),geom,items,'phase',deg)
b=(M/'assembly_full.glb').read_bytes()
l=struct.unpack_from('<I',b,12)[0]
doc=json.loads(b[20:20+l]);buf=bytearray(b[28+l:])
def acc(a,path):
 data=np.asarray(a,dtype='<f4')
 doc['bufferViews'].append(dict(buffer=0,byteOffset=len(buf),byteLength=data.nbytes))
 buf.extend(data.tobytes())
 d=dict(componentType=5126,bufferView=len(doc['bufferViews'])-1,type=path,count=len(a))
 if path=='SCALAR':d.update(min=[0],max=[12])
 doc['accessors'].append(d)
 return len(doc['accessors'])-1
ns=doc['nodes']

angles=np.linspace(-90,1350,2881)
t=acc([(a+90)/120 for a in angles],'SCALAR')
clip=dict(name='Four indexes in 12 seconds',channels=[],samplers=[])
for j,group in enumerate(['input','output']):
 center=0.0 if j==0 else C
 members=[k for k,n in enumerate(ns) if n.get('extras',{}).get('motion_group')==group]
 pivot=len(ns)
 for k in members:
  ns[0]['children'].remove(k);ns[k]['translation'][0]-=center
 ns.append(dict(name=group+'_axis',children=members,translation=[center,0.,0.]))
 ns[0]['children'].append(pivot)
 q=[transform([center,0.,0.],group,a)[1] for a in angles]
 ns[-1]['rotation']=q[0]
 out=acc(q,'VEC4')
 clip['channels'].append(dict(sampler=j,target=dict(node=pivot,path='rotation')))
 clip['samplers'].append(dict(input=t,output=out,interpolation='LINEAR'))
doc['animations']=[clip];doc['buffers'][0]['byteLength']=len(buf)
doc['asset']['extras']['variant']='animated'
doc['scenes'][0]['name']='GD04 four indexes'
h=json.dumps(doc,separators=(',',':'),allow_nan=False).encode();h+=b' '*(-len(h)%4)
(M/'GD04-Motion.glb').write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4e4f534a)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
