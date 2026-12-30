"""Rebuild the animated assembly from local STEP solids. Pass a fresh .glb path."""
from pathlib import Path
import sys,json,numpy as np,math,struct,cadquery as cq
src=Path(__file__).resolve().parents[1]
M=src/'machines'/'machine_007_ratchet_wrench_head'
L=src/'parts_library'
items=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
for row in items:row['part_number']=int(row['part_ref'][1:3])
def ref(i):return next(a['part_ref'] for a in items if a['part_number']==i)
def uid(i,k=1):return f'{ref(i)}_{k:02d}'

from kinematics import state,local
def mat(i):
 h=['233E56','7692A3','DCA255','EFBB61','F2A129','C23831','D5DDE0','5C7884','BAC9D4','EDF4F5','718B99','A9BCC0','324A5A'][i-1]
 return ('Finish '+h,h,.38 if i in [1,5,6] else .70,.30 if i!=1 else .39)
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
 v,f=sample(shape[0],.002 if i in (7,12) else .003,.15 if i in (7,12) else .068 if i==10 else .055)
 print(ref(i),len(f),'triangles',flush=True)
 vv,idx,inv=np.unique(np.round(v,6),axis=0,return_index=True,return_inverse=True)
 v=(v[idx]).astype('<f4')
 f=inv.ravel()[f]
 f=f[np.all(np.diff(np.sort(f,axis=1),axis=1)>0,axis=1)]
 f=f.astype('<u2' if len(v)<65535 else '<u4')
 return v,f
def lin(n):
 x=int(n,16)/255
 return round(x/12.92 if x<=.04045 else ((x+.055)/1.055)**2.4,7)
def write(path,geom,items,single=False):
 mode='single' if single else 'animated'
 name=ref(items[0]['part_number']) if single else M.name
 R={'name':name+'_frame','rotation':[-math.sqrt(.5),0,0,math.sqrt(.5)],'scale':[.001]*3,'children':list(range(1,len(items)+1)),'extras':{'source_units':'mm','source_up':'+Z','purpose':'Map millimetres and Z-up to glTF metres and Y-up.'}}
 src={'asset':{'version':'2.0','generator':'RW24 revision 1','extras':{'variant':mode,'cad_up_axis':'Z','cad_length_unit':'mm','normal_mode':'flat by triangle winding'}},'scene':0,'scenes':[{'name':name,'nodes':[0]}],'nodes':[R],'meshes':[],'accessors':[],'materials':[],'bufferViews':[]}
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
   node={'name':a['instance_id'],'mesh':meshidx[i],'extras':{k:a[k] for k in ['part_ref','part_number','instance_id','mask_id','motion_group']},'translation':list(a['translation_mm']),'rotation':[0,0,0,1]}
  src['nodes'].append(node)
 while len(buf)%4:buf.append(0)
 src['buffers']=[{'byteLength':len(buf)}]
 if not single:animate(src,buf)
 h=json.dumps(src,separators=(',',':'),allow_nan=False).encode()
 h+=b' '*(-len(h)%4)
 path.write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4e4f534a)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
def animate(doc,buf):
 def acc(a,path):
  data=np.asarray(a,dtype='<f4')
  doc['bufferViews'].append(dict(buffer=0,byteOffset=len(buf),byteLength=data.nbytes))
  buf.extend(data.tobytes())
  d=dict(componentType=5126,bufferView=len(doc['bufferViews'])-1,type=path,count=len(a))
  if path=='SCALAR':d.update(min=[0],max=[8])
  doc['accessors'].append(d)
  return len(doc['accessors'])-1
 ns=doc['nodes']
 
 times=np.arange(1921)/240
 t=acc(times,'SCALAR')
 clip=dict(name='Four working strokes',channels=[],samplers=[])
 def channel(j,key,seq):
  idx=acc(seq,'VEC4' if key=='rotation' else 'VEC3')
  clip['channels'].append(dict(sampler=len(clip['samplers']),target=dict(node=j,path=key)))
  clip['samplers'].append(dict(input=t,output=idx,interpolation='LINEAR'))
 ns[0]['children']=[]
 for group in ('head','rotor'):
  members=[j for j,n in enumerate(ns) if 'mesh' in n and (n['extras']['motion_group']=='rotor')==(group=='rotor')]
  pivot=len(ns);ns[0]['children'].append(pivot)
  ns.append(dict(name=group+'_axis',children=members))
  angles=[math.radians(state(t)['output_deg' if group=='rotor' else 'head_deg'])/2 for t in times]
  channel(pivot,'rotation',[[0,0,math.sin(a),math.cos(a)] for a in angles])
 for j in [8,9]:
  g=ns[j]['extras']['motion_group']
  pairs=[local(ns[j]['translation'],g,t) for t in times]
  channel(j,'translation',[a for a,b in pairs])
  if g=='spring':channel(j,'scale',[b for a,b in pairs])
 doc['animations']=[clip];doc['buffers'][0]['byteLength']=len(buf)
 doc['asset']['extras']['variant']='animated'
 doc['scenes'][0]['name']='RW24 pawl and wheel'
if __name__=='__main__':
 if len(sys.argv)!=2:raise SystemExit('Supply a new .glb path')
 path=Path(sys.argv[1])
 if path.exists():raise FileExistsError(path)
 write(path,{i:get(i) for i in range(1,14)},items)
