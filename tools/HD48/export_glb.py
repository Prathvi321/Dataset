"""Generate the one animated GLB from installed placements and local STEP solids."""
from pathlib import Path
import cadquery as cq, numpy as np,sys,json,struct,math
from triangulate import sample
from kinematics import transform
D=Path(__file__).resolve().parents[1]
M=D/'machines'/'machine_006_hand_drill'
L=D/'parts_library'
items=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
def ref(i):return next(a['part_ref'] for a in items if int(a['part_ref'][1:3])==i)
def mat(i):
 h=['15565E','9E4823','DBA351','A34E27','8399A5','BD8947','B83229','BDC7CD','D29E4C','ABBCCC','A04C25','9DAFBB','D19B50','C6964B','91A6B2','AEBBC2','C1CCD2','263B49','8295A2'][i-1]
 return ('Finish '+h,h,.01 if i in (2,4,11) else .27 if i in (1,7,18) else .68,.43 if i in (2,4,11,18) else .31)
def get(i):
 s,=cq.importers.importStep(str(L/ref(i)/'model.step')).solids().vals()
 assert s.isValid()
 v,f=sample(s,.004 if i in (7,14) else .005 if i==19 else .003,.055 if i in (7,14) else .105 if i==19 else .05)
 print(ref(i),len(f),'triangles',flush=True)
 vv,idx,inv=np.unique(np.round(v,6),axis=0,return_index=True,return_inverse=True)
 faces=inv.ravel()[f]
 faces=faces[np.all(np.diff(np.sort(faces),axis=1)>0,axis=1)]
 return v[idx].astype('<f4'),faces.astype('<u2' if len(idx)<65535 else '<u4')
def lin(n):return round((int(n,16)/255/12.92 if int(n,16)/255<=.04045 else ((int(n,16)/255+.055)/1.055)**2.4),7)
def write(path,geom,items,single=False):
 name=items[0]['part_ref'] if single else 'HD48'
 mode='part' if single else 'crank'
 R={'name':name+'_frame','rotation':[-math.sqrt(.5),0,0,math.sqrt(.5)],'scale':[.001]*3,'children':list(range(1,len(items)+1)),'extras':{'source_units':'mm','source_up':'+Z','purpose':'Map millimetres and Z-up to glTF metres and Y-up.'}}
 src={'asset':{'version':'2.0','generator':'HD48 release 1.0','extras':{'variant':mode,'cad_up_axis':'Z','cad_length_unit':'mm','normal_mode':'flat by triangle winding'}},'scene':0,'scenes':[{'name':name,'nodes':[0]}],'nodes':[R],'meshes':[],'accessors':[],'materials':[],'bufferViews':[]}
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
  i=int(a['part_ref'][1:3]);n=ref(i)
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
   node={'name':a['instance_id'],'mesh':meshidx[i],'extras':{k:a[k] for k in ['part_ref','instance_id','mask_id','motion_group']},'translation':a['translation_mm'],'rotation':[0,0,0,1]}
  src['nodes'].append(node)
 if not single:
  def anim_acc(data,typ):
   while len(buf)%4:buf.append(0)
   arr=np.array(data,dtype='<f4')
   src['bufferViews'].append(dict(buffer=0,byteOffset=len(buf),byteLength=arr.nbytes));buf.extend(arr.tobytes())
   d=dict(componentType=5126,bufferView=len(src['bufferViews'])-1,type=typ,count=len(arr))
   if typ=='SCALAR':d.update(min=[0],max=[3])
   src['accessors'].append(d);return len(src['accessors'])-1
  times=np.linspace(0,3,721);tick=anim_acc(times,'SCALAR')
  clip=dict(name='20 rpm hand crank | 60 rpm spindle',channels=[],samplers=[])
  sam={}
  for j,r in enumerate(items,1):
   group=r['motion_group']
   if group=='ground':continue
   tr=r['translation_mm']
   for key,k,typ in [('rotation',1,'VEC4'),('translation',0,'VEC3')]:
    if key=='rotation' and group=='grip':continue
    if key=='translation' and (group=='output' or group=='wheel' and tr[0]==0 and tr[2]==0):continue
    sign=(group,key) if k else (j,key)
    if sign not in sam:
     out=anim_acc([transform(tr,group,t*120)[k] for t in times],typ)
     sam[sign]=len(clip['samplers'])
     clip['samplers'].append(dict(input=tick,output=out,interpolation='LINEAR'))
    clip['channels'].append(dict(sampler=sam[sign],target=dict(node=j,path=key)))
  src['animations']=[clip]
 while len(buf)%4:buf.append(0)
 src['buffers']=[{'byteLength':len(buf)}]
 h=json.dumps(src,separators=(',',':'),allow_nan=False).encode()
 h+=b' '*(-len(h)%4)
 path.write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4e4f534a)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
if __name__=='__main__':
 if len(sys.argv)!=2:raise SystemExit('Provide a new output path ending in .glb')
 p=Path(sys.argv[1]);assert not p.exists()
 write(p,{i:get(i) for i in range(1,20)},items)
