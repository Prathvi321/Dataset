"""Verify local research, labelled observations and binary geometry with Python, NumPy and Pillow.
Run from anywhere. Pass --report when rebuilding to replace the generated QA reports."""
from pathlib import Path
import math,sys,hashlib,struct,csv,json
import numpy as np
from PIL import Image
from mechanics import evaluate,functions
from formula import calculate
R=Path(__file__).resolve().parents[1]
def J(p):return json.loads((R/p).read_text('utf8'))
def L(p):return [json.loads(s) for s in (R/p).read_text('utf8').splitlines()]
def check(ok,note):
 if not ok:raise ValueError(note)
def report(name,v):
 if '--report' in sys.argv:(R/'validation'/(name+'.json')).write_text(json.dumps(v,indent=2)+'\n')
def glb(path):
 raw=path.read_bytes()
 magic,ver,size,n,kind=struct.unpack_from('<4s4I',raw)
 check((magic,ver,size,kind)==(b'glTF',2,len(raw),0x4E4F534A),path)
 data=json.loads(raw[20:20+n]);size,tag=struct.unpack_from('<I4s',raw,20+n);start=28+n
 check(tag==b'BIN\x00' and start+size==len(raw) and 'uri' not in data['buffers'][0],path)
 def access(i):
  o=data['accessors'][i];v=data['bufferViews'][o['bufferView']]
  dims={'SCALAR':1,'VEC3':3,'VEC4':4}[o['type']]
  dtype={5126:'<f4',5125:'<u4'}[o['componentType']]
  a=np.frombuffer(raw,dtype=dtype,count=o['count']*dims,offset=start+v['byteOffset']).reshape(-1,dims)
  check(np.isfinite(a).all(),path)
  return a.astype(float)
 cloud=[];sizes={}
 for node in data['nodes'][1:]:
  p=data['meshes'][node['mesh']]['primitives'][0]
  verts=access(p['attributes']['POSITION'])*1000
  norm=access(p['attributes']['NORMAL'])
  faces=access(p['indices']).astype('i4').reshape(-1,3)
  check(len(verts)==len(norm) and (abs(np.linalg.norm(norm,axis=1)-1)<.0002).all() and faces.min()>=0 and faces.max()<len(verts),path)
  a,b,c=verts[faces].transpose(1,0,2)
  vol=np.einsum('ij,ij->',a,np.cross(b-a,c-a))/6
  check(vol>0,path)
  sizes[node['name']]=vol
  cloud.append(verts+np.asarray(node['translation'])*1000)
 allp=np.concatenate(cloud)
 return data,access,np.stack([allp.min(0),allp.max(0)]),sizes
def run():
 manifest=J('manifest.json');profs={p['id']:p for p in L('training/tools.jsonl')}
 refs={t['id'] for t in L('research/sources.jsonl')}
 mats=J('materials_library.json');eqs=J('research/equations.json')['catalogue']
 geom={m['tool_id']:m for m in J('validation/geometry.json')}
 solids={o['part_ref']:o for o in J('validation/solid_properties.json')}
 groups={a['id'] for a in L('training/groups.jsonl')}
 for a in profs.values():
  check(a['group'] in groups and set(a['context'])<=refs and set(a['physics'])<=eqs.keys() and set(a['example_materials'].values())<=mats.keys(),a['id'])
 for a in [*eqs.values(),*mats.values(),*L('training/groups.jsonl')]:
  check(set(a['context'])<=refs,a)
 for a in L('research/reference_examples.jsonl'):check(a['source'] in refs and a['tool'] in profs,a)
 for a in eqs.values():check(math.isclose(calculate(a),a['expected'],rel_tol=1e-8),a)
 for q in L('training/questions.jsonl'):
  for p in q['evidence']+[q[x] for x in ['mask','image'] if x in q]:check((R/p).is_file(),p)
  check(set(q['tools'])<=profs.keys(),q)
 for q in L('training/interfaces.jsonl'):check({q['subject'],q['object']}<=profs.keys(),q)
 for ref,a in solids.items():
  path=R/'parts_library'/ref
  d=J(path/'part_base.json')
  step=a['step_import']
  check(step['valid'] and step['solids']==1 and a['oriented'] and not a['boundary_or_nonmanifold_edges'],ref)
  check(math.isclose(d['volume_mm3'],step['mm3'],rel_tol=.00002),ref)
  check(d['material_id'] in mats,ref)
  dat,ac,b,vs=glb(path/'model.glb')
  check(len(vs)==1 and math.isclose(sum(vs.values()),d['volume_mm3'],rel_tol=.006),ref)
  check(np.max(abs(b.mean(axis=0)))<.08,ref)
  with Image.open(path/'iso.png') as im:im.verify()
 views=visible=cases=0;animations=[];rows=[];cells={}
 for m in manifest['assets']:
  folder=R/m['path'];k=m['tool_id'];md=J(folder/'machine_metadata.json')
  g=geom[k];s=g['step']
  check(s['valid'] and s['solids']==m['parts'] and not g['overlaps_at_rest'] and math.isclose(s['volume_mm3'],s['native_volume_mm3'],rel_tol=2.e-5),k)
  instances=L(folder/'instances.jsonl')
  byname={o['instance_id']:o for o in instances}
  dat,ac,bb,vs=glb(folder/'assembly_full.glb')
  check(vs.keys()==byname.keys() and np.max(abs(bb-g['bounds_mm']))<.095,k)
  for n in dat['nodes'][1:]:
   item=byname[n['name']]
   check(n['extras']['mask_id']==item['mask_id'] and math.isclose(vs[n['name']],solids[item['part_ref']]['step_import']['mm3'],rel_tol=.006),n)
  check(bool(dat.get('animations'))==m['animated'],k)
  if m['animated']:
   clip=dat['animations'][0];count=0
   for ch in clip['channels']:
    sp=clip['samplers'][ch['sampler']];t=ac(sp['input']).ravel();v=ac(sp['output'])
    node=dat['nodes'][ch['target']['node']];motion=md['motions'][byname[node['name']]['motion_group']]
    u=.5-.5*np.cos(2*np.pi*t/3)
    check(len(t)==len(v)==97 and np.all(np.diff(t)>0) and t[0]==0 and t[-1]==3,k)
    if ch['target']['path']=='rotation':
     a=u*math.radians(motion['angle_deg'])/2
     expected=np.column_stack([np.outer(np.sin(a),motion['axis']),np.cos(a)])
     check(np.max(abs(np.linalg.norm(v,axis=1)-1))<1e-6,k)
    else:expected=np.array(node['translation'])+np.outer(u,motion['translation_mm'])*.001
    check(np.max(abs(v-expected))<2e-6,k);count+=len(t)
    dims=md['variant_dimensions']
    if 'pitch_mm' in dims and motion['angle_deg']:
     check(math.isclose(motion['angle_deg']/360*dims['pitch_mm'],motion['translation_mm'][0]),k)
   animations.append(dict(tool_id=k,channels=len(clip['channels']),samples_checked=count))
  cams=J(folder/'cameras.json')['views'];check(len(cams)==m['views'],k)
  for v in cams:
   basis=np.array([v[a] for a in ['camera_right','camera_up','towards_camera']])
   check(np.allclose(basis@basis.T,np.eye(3)) and np.linalg.det(basis)>.999 and v['mm_per_depth_unit']>0,k)
   name=v['image']
   with Image.open(folder/'renders'/name) as im:
    check(im.size==(v['width_px'],v['height_px']) and im.mode=='RGB',name);im.verify()
   ids=np.array(Image.open(folder/'masks'/name));z=np.array(Image.open(folder/'depth'/name))
   check(ids.shape==z.shape==(v['height_px'],v['width_px']) and z.dtype.itemsize>=2 and np.array_equal(ids==0,z==0),k)
   count=np.bincount(ids.ravel())
   check(len(count)<=1+len(instances) and set(np.nonzero(count)[0])-{0}=={o['mask_id'] for o in v['visible']},k)
   for obj in v['visible']:
    x,y,w,h=obj['bbox_xywh_px'];ix=obj['mask_id'];region=(ids[y:y+h,x:x+w]==ix)
    check(region.sum()==count[ix]==obj['pixels'] and all(vv.any() for vv in [region[0],region[-1],region[:,0],region[:,-1]]),k)
   visible+=len(v['visible']);views+=1
  phy=J(folder/'physics.json');key=phy['scenario_equation'];res=functions[key][1]
  with open(folder/'scenarios.csv') as f:
   for row in csv.DictReader(f):
    row.pop('case_id');goal=float(row.pop(res))
    check(math.isclose(evaluate(key,{a:float(b) for a,b in row.items()}),goal,rel_tol=1e-9),k);cases+=1
  rows.append(dict(tool_id=k,views=len(cams),visible_instances=sum(len(o['visible']) for o in cams)))
 for row in L('training/vision.jsonl'):
  for field in ['rgb','mask','depth','camera','instances','glb','step']:check((R/row[field]).exists(),row[field])
 check(len(L('training/vision.jsonl'))==views==manifest['counts']['calibrated_views'],'view count')
 report('vision',dict(views=views,visible_instances=visible,by_tool=rows))
 report('animation',animations);report('physics_checks',dict(verified_catalogue_examples=len(eqs),scenario_rows_recomputed=cases,comparison='relative tolerance 1e-8 for the rounded catalogue and 1e-9 for scenarios'))
 if '--report' not in sys.argv:
  for line in (R/'SHA256SUMS').read_text().splitlines():
   sig,p=line.split('  ',1)
   check(hashlib.sha256((R/p).read_bytes()).hexdigest()==sig,p)
 print('Verified',len(solids),'part designs,',len(geom),'assemblies,',len(animations),'clips,',views,'views,',visible,'visible objects,',cases,'cases.')
if __name__=='__main__':run()
