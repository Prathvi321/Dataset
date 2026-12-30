"""Rebuild named assembly and component CAD and the intermediate triangle archive.
Usage: python tools/build_cad.py OUT CACHE [tool_id ...] from the dataset root.
"""
from cad import *
import os,sys,traceback,time,json,struct,hashlib,multiprocessing as mp
from pathlib import Path as P
from OCP.BRepMesh import BRepMesh_IncrementalMesh
root=P(__file__).resolve().parents[1]
records={r['id']:r for r in map(json.loads,(root/'training/tools.jsonl').read_text().splitlines())}
def save(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,default=lambda k:k.tolist())+'\n')
def rgb(k):return np.array(list(bytes.fromhex(palette[k][0])))/255
def tess(s):
 BRepMesh_IncrementalMesh(s.wrapped,.035,False,.13,False)
 p,f=s.tessellate(.09,.18)
 p=np.array([q.toTuple() for q in p]);f=np.asarray(f)
 # Check opposite directed edges after welding CAD face seams.
 uniq,ind,inv=np.unique(p.round(6),axis=0,return_index=True,return_inverse=True)
 inv=inv.ravel()
 t=inv[f];f=f[(t[:,0]!=t[:,1])&(t[:,0]!=t[:,2])&(t[:,1]!=t[:,2])];t=inv[f]
 edges=np.vstack([t[:,[i,(i+1)%3]] for i in range(3)])
 _,ct=np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
 bad=int((ct!=2).sum())
 winding=len(np.unique(edges,axis=0))==len(edges)
 a,b,d=p[f].transpose(1,0,2)
 norm=np.cross(b-a,d-a)
 vol=np.einsum('ij,ij->',norm,a)/6
 N=np.zeros_like(p)
 for k in range(3):np.add.at(N,f[:,k],norm)
 N/=np.maximum(1e-15,np.linalg.norm(N,axis=1,keepdims=True))
 tiny=np.linalg.norm(N,axis=1)<.5;N[tiny]=[0,0,1]
 used,faces=np.unique(f.ravel(),return_inverse=True)
 return p[used],N[used],faces.reshape(-1,3),dict(triangles=len(f),boundary_or_nonmanifold_edges=bad,oriented=bool(winding),mesh_volume_mm3=vol)
def glb(path,src,poses,origin):
 doc=dict(asset={'version':'2.0','generator':'HT02 • CAD to metric glTF'},scene=0,scenes=[{'nodes':[0]}],nodes=[dict(name='CAD_Z_up_to_glTF_Y_up',rotation=[-sqrt(.5),0,0,sqrt(.5)],children=[])],meshes=[],accessors=[],bufferViews=[],materials=[])
 buf=bytearray()
 def push(x,kind,idx=False):
  y=np.ascontiguousarray(x,dtype='<u4' if idx else '<f4')
  b=len(doc['bufferViews']);doc['bufferViews'].append(dict(buffer=0,byteOffset=len(buf),byteLength=y.nbytes));buf.extend(y.tobytes())
  entry=dict(bufferView=b,componentType=5125 if idx else 5126,count=len(y),type=kind,min=np.atleast_1d(y.min(axis=0)).tolist(),max=np.atleast_1d(y.max(axis=0)).tolist())
  doc['accessors'].append(entry);return len(doc['accessors'])-1
 ani=dict(name='Demonstration',channels=[],samplers=[])
 def channel(i,target,frames):
  k=len(ani['samplers']);ani['samplers'].append(dict(input=times,output=push(frames,'VEC4' if target=='rotation' else 'VEC3'),interpolation='LINEAR'))
  ani['channels'].append(dict(sampler=k,target=dict(node=i,path=target)))
 if poses:
  t=np.linspace(0,3,97);times=push(t,'SCALAR');w=.5-.5*np.cos(t*(2*pi/3))
 for j,(name,p,n,f,finish,key,mask) in enumerate(src):
  motion=poses.get(key)
  pivot=np.array(motion['pivot_mm']) if motion else np.array(origin)
  color=rgb(finish);lin=np.where(color<=.04045,color/12.92,((color+.055)/1.055)**2.4)
  metal=palette[finish][2]>2550
  doc['materials'].append(dict(name=finish,pbrMetallicRoughness=dict(baseColorFactor=[*lin,1],metallicFactor=.55 if metal else 0,roughnessFactor=.32 if metal else .57)))
  prim=dict(attributes=dict(POSITION=push((p-pivot)*.001,'VEC3'),NORMAL=push(n,'VEC3')),indices=push(f.ravel(),'SCALAR',True),material=j)
  doc['meshes'].append(dict(name=name,primitives=[prim]))
  i=len(doc['nodes']);doc['nodes'][0]['children'].append(i)
  pos=(pivot-origin)*.001
  doc['nodes'].append(dict(name=name,mesh=j,translation=list(pos),extras={'mask_id':mask}))
  if motion:
   if motion['angle_deg']:
    a=w*radians(motion['angle_deg'])/2
    channel(i,'rotation',np.column_stack((np.outer(np.sin(a),motion['axis']),np.cos(a))))
   if any(motion['translation_mm']):channel(i,'translation',pos+np.outer(w,motion['translation_mm'])*.001)
 if ani['channels']:doc['animations']=[ani]
 doc['buffers']=[dict(byteLength=len(buf))]
 h=json.dumps(doc,separators=(',',':')).encode();h+=b' '*(-len(h)%4)
 path.write_bytes(struct.pack('<4sIIII',b'glTF',2,28+len(h)+len(buf),len(h),0x4E4F534A)+h+struct.pack('<I4s',len(buf),b'BIN\0')+buf)
def make(k):
 st=time.time();m=Build(k)
 try:
  fn,v=builders[k];fn(m,v)
  g='machine_%03d_%s'%(list(records).index(k)+1,k);folder=out/'machines'/g;folder.mkdir(exist_ok=True,parents=True)
  objs=[];source=[];mesh={};paircheck=[];cad=c.Assembly(name=g)
  centers=[];bounds=[]
  for name,s,*_ in m.parts:
   bb=s.BoundingBox();bounds.append(np.array([[bb.xmin,bb.ymin,bb.zmin],[bb.xmax,bb.ymax,bb.zmax]]))
  span=np.array([np.min(bounds,axis=0)[0],np.max(bounds,axis=0)[1]])
  origin=span.mean(axis=0);diag=max(span[1]-span[0])
  for i,(name,s,finish,role,mov,exp) in enumerate(m.parts):
   ref=k+'__'+name;pid=ref+'_01';center=bounds[i].mean(axis=0)
   path=out/'parts_library'/ref;path.mkdir(exist_ok=True,parents=True)
   local=s.translate(tuple(-center))
   p,n,f,test=tess(s);vol=s.Volume()
   cad.add(local,loc=c.Location(V(*(center-origin))),color=c.Color(*rgb(finish)),name=pid)
   local.exportStep(str(path/'model.step'))
   item=(pid,p,n,f,finish,mov,i+1);source.append(item)
   glb(path/'model.glb',[item],{},center)
   mesh['p%d'%i]=p-origin;mesh['f%d'%i]=f;mesh['n%d'%i]=n
   extra=np.array(exp if exp else (0,0,i-(len(m.parts)-1)/2))
   if exp is None:extra[2]*=.19
   else:extra=extra*.16
   extra*=diag
   q=dict(instance_id=pid,part_ref=ref,mask_id=i+1,name=name,role=role,finish=finish,material_id=palette[finish][1],translation_mm=center-origin,exploded_translation_mm=center-origin+extra,motion_group=mov or 'fixed',extents_mm=bounds[i][1]-bounds[i][0],centroid_local_mm=np.array(s.Center().toTuple())-center,volume_mm3=vol,surface_area_mm2=s.Area(),mass_kg=vol*palette[finish][2]*1e-9,mesh=test)
   objs.append(q)
   for j,(on,other,*_) in enumerate(m.parts[:i]):
    size=np.minimum(bounds[i][1],bounds[j][1])-np.maximum(bounds[i][0],bounds[j][0])
    if np.all(size>.00001):
     overlap=s.intersect(other).Volume()
     if abs(overlap)>1e-5:paircheck.append([name,on,overlap])
  cad.export(str(folder/'assembly_full.step'))
  glb(folder/'assembly_full.glb',source,m.move,origin)
  for key,d in m.move.items():d['pivot_mm']=np.asarray(d['pivot_mm'])-origin
  # Independent reimport of each assembly after STEP translation.
  stp=c.importers.importStep(str(folder/'assembly_full.step')).val()
  solids=stp.Solids()
  steptest=dict(solids=len(solids),valid=stp.isValid(),volume_mm3=sum(v.Volume() for v in solids),native_volume_mm3=sum(o['volume_mm3'] for o in objs))
  info=dict(id=k,machine_id=g,parts=objs,dims=m.dims,notes=m.note,motion=m.move,bounds_mm=span-origin,step=steptest,overlaps=paircheck,detail=[*(np.array(m.detail[:3])-origin),m.detail[3]] if m.detail else None)
  np.savez(cache/(k+'.npz'),**mesh)
  save(cache/(k+'.json'),info)
  err=[a['name'] for a in objs if a['mesh']['boundary_or_nonmanifold_edges'] or not a['mesh']['oriented'] or a['mesh']['mesh_volume_mm3']<0]
  print('OK',k,len(m.parts),round(time.time()-st,2), 'CHECK '+str((paircheck,err,steptest)) if (err or paircheck or len(solids)!=len(m.parts) or not steptest['valid']) else '',flush=True)
 except Exception:print('FAILED',k,traceback.format_exc(),flush=True)
if __name__=='__main__':
 out=P(sys.argv[1]);cache=P(sys.argv[2]);cache.mkdir(exist_ok=True,parents=True)
 with mp.get_context('fork').Pool(int(os.getenv('JOBS','4'))) as pool:pool.map(make,sys.argv[3:] or list(builders),chunksize=1)
