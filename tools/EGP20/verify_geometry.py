"""Verify the EGP20 GLB files from the unpacked dataset. Requires Python, NumPy and SciPy."""
from pathlib import Path
import json,struct,numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
D=Path(__file__).resolve().parents[1]
M=D/'machines'/'machine_002_external_gear_pump'
def read(path):
 data=path.read_bytes()
 magic,version,n,jlen,jtype=struct.unpack_from('<4sIIII',data)
 assert (magic,version,n,jtype)==(b'glTF',2,len(data),0x4e4f534a)
 doc=json.loads(data[20:20+jlen])
 blen,btype=struct.unpack_from('<I4s',data,20+jlen)
 assert btype==b'BIN\0' and blen+28+jlen==n and doc['buffers']==[dict(byteLength=blen)]
 assert 'extensionsRequired' not in doc
 start=28+jlen
 def acc(idx):
  a=doc['accessors'][idx];b=doc['bufferViews'][a['bufferView']]
  size={'VEC3':3,'SCALAR':1}[a['type']]
  dtype={5126:'<f4',5125:'<u4',5123:'<u2'}[a['componentType']]
  assert b['buffer']==0 and b['byteOffset']%4==0
  assert b['byteLength']==a['count']*size*np.dtype(dtype).itemsize
  assert b['byteOffset']+b['byteLength']<=blen
  arr=np.frombuffer(data,dtype,a['count']*size,start+b['byteOffset']).reshape(-1,3)
  if size==3:
   assert np.array_equal(arr.min(0),a['min']) and np.array_equal(arr.max(0),a['max'])
  return arr
 shapes={}
 for mesh in doc['meshes']:
  prim,=mesh['primitives']; assert prim['mode']==4
  assert prim['material']<len(doc['materials'])
  shapes[mesh['name']]=(acc(prim['attributes']['POSITION']),acc(prim['indices']))
 root=doc['nodes'][0]
 assert root['children']==list(range(1,len(doc['nodes'])))
 assert np.allclose(root['rotation'],[-.5**.5,0,0,.5**.5]) and root['scale']==[.001]*3
 return doc,shapes
def geom(v,f):
 v=v.astype(float);f=f.astype(np.int64)
 n=len(v);assert np.isfinite(v).all() and f.min()==0 and f.max()==n-1
 assert len(np.unique(v,axis=0))==n and len(np.unique(f))==n
 assert len(np.unique(np.sort(f,axis=1),axis=0))==len(f)
 a,b,c=v[f].transpose(1,0,2);cr=np.cross(b-a,c-a)
 vol=float(np.sum(cr*a)/6)
 area=np.linalg.norm(cr,axis=1)*.5
 assert vol>0 and area.min()>1.e-10
 # An edge and its reverse must each occur once.
 x=f.ravel();y=np.roll(f,-1,axis=1).ravel()
 forward=x*n+y;backward=y*n+x;order=np.argsort(forward)
 assert len(np.unique(forward))==len(forward) and np.array_equal(forward[order],np.sort(backward))
 def comps(a,b,n):
  mat=csr_matrix((np.ones(len(a),dtype='uint8'),(a,b)),shape=(n,n))
  return connected_components(mat,directed=False,return_labels=False)
 assert comps(x,y,n)==1
 # The incident half-edges must form one fan about every vertex.
 prev=np.roll(np.arange(len(x)).reshape(-1,3),1,axis=1).ravel()
 twin=order[np.searchsorted(forward[order],backward)]
 assert comps(np.arange(len(x)),twin[prev],len(x))==n
 ext=v.max(0)-v.min(0)
 assert np.max(np.abs((v.max(0)+v.min(0))/2))<.004
 return dict(vertices=n,triangles=len(f),volume_mm3=round(vol,7),surface_area_mm2=round(float(area.sum()),6),bounds_size_mm=ext.round(6).tolist(),min_triangle_area_mm2=float(area.min()),connected_shells=1,watertight=True,nonmanifold_edges=0,nonmanifold_vertices=0,winding_consistent=True,outward=True,unused_vertices=0,duplicate_faces=0,degenerate_faces=0)
def validate():
 ref={};qa={}
 st=json.loads((D/'validation'/'step.json').read_text())
 for path in sorted((D/'parts_library').glob('*/model.glb')):
  name=path.parent.name;doc,sh=read(path)
  assert list(sh)==[name] and doc['nodes'][1]['name']==name
  ref[name]=sh[name]
  q=geom(*sh[name])
  s=next(a for a in st if a['instance_id']==name+'_01')
  q['cad_volume_mm3']=s['volume_mm3']
  q['volume_error_percent']=round(100*abs(q['volume_mm3']/s['volume_mm3']-1),7)
  q['max_size_error_mm']=round(float(np.max(abs(np.diff(s['bbox_mm'],axis=0)-q['bounds_size_mm']))),7)
  print(name,q['triangles'],q['volume_error_percent'],q['max_size_error_mm'],flush=True)
  assert q['volume_error_percent']<.10 and q['max_size_error_mm']<.010
  qa[name]=q
 assert len(ref)==12
 checks={}
 for mode in ['full','exploded']:
  doc,sh=read(M/('assembly_'+mode+'.glb'))
  assert set(ref)==set(sh) and len(doc['nodes'])==24
  for name in ref:
   for a,b in zip(sh[name],ref[name]):assert np.array_equal(a,b)
  allpos=[];count=0
  for node,s in zip(doc['nodes'][1:],st):
   name=doc['meshes'][node['mesh']]['name']
   assert node['name']==s['instance_id']==node['extras']['instance_id'] and node['extras']['part_ref']==name
   v,f=ref[name];count+=len(f)
   assert node['rotation'] in ([0,0,1,0],[0,0,0,1])
   v=v.astype(float)*([-1,-1,1] if node['rotation'][2] else [1,1,1])+node['translation']
   bb=np.stack([v.min(0),v.max(0)])
   if mode=='full':assert np.max(abs(bb-s['bbox_mm']))<.01
   allpos.append(bb)
  checks[mode]=dict(instances=len(allpos),triangles=count,matched_unique_meshes=len(sh),bounds_mm=np.array([np.min(allpos,axis=(0,1)),np.max(allpos,axis=(0,1))]).round(6).tolist())
 print(checks,flush=True)
 return dict(parts=qa,assemblies=checks)
if __name__=='__main__':
 out=validate()
 print('Geometry checks passed.')
 if not (D/'validation'/'geometry.json').exists():(D/'validation'/'geometry.json').write_text(json.dumps(out,indent=2)+'\n')
