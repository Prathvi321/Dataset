"""Verify the HD48 GLB files from the unpacked dataset. Requires Python, NumPy and SciPy."""
from pathlib import Path
import json,struct,numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
D=Path(__file__).resolve().parents[1]
M=D/'machines'/'machine_006_hand_drill'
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
 doc,sh=read(M/'HD48-Motion.glb')
 ref=json.loads((D/'validation'/'solid_properties.json').read_text())
 rows=list(map(json.loads,(M/'instances.jsonl').read_text().splitlines()))
 assert len(sh)==len(ref)==19 and len(doc['nodes'])==21 and len(rows)==20
 totals={};count=0
 for node,row in zip(doc['nodes'][1:],rows):
  assert all(node['extras'][k]==row[k] for k in node['extras'])
  assert node['name']==row['instance_id'] and np.allclose(node['translation'],row['translation_mm'])
  name=row['part_ref'];v,f=sh[name]
  count+=len(f)
  if name in totals:continue
  print(name,len(f),flush=True)
  q=geom(v,f);s=ref[name]
  q['volume_error_percent']=100*abs(q['volume_mm3']/s['volume_mm3']-1)
  q['max_size_error_mm']=float(np.max(abs(np.subtract(s['size_mm'],q['bounds_size_mm']))))
  print(q['volume_error_percent'],q['max_size_error_mm'],flush=True)
  assert q['volume_error_percent']<.12 and q['max_size_error_mm']<.03
  totals[name]=q
 return dict(parts=totals,installed_triangles=count)
if __name__=='__main__':
 out=validate()
 path=D/'validation'/'geometry.json'
 if not path.exists():path.write_text(json.dumps(out,indent=2)+'\n')
