"""Independent CAD contact checks, using master STEP geometry at selected times."""
from verify_step import rows,read,D,Q
from kinematics import state
import json
def body(k):
 row=rows[k-1]
 return read(D/'parts_library'/row['part_ref']/'model.step')[0].translate(tuple(row['translation_mm']))
wheel=body(7);pawl=body(8);case=body(1)
def test(angle,lift):
 a=wheel.rotate((0,0,0),(0,0,1),angle)
 b=pawl.translate((lift,0,0))
 return dict(relative_deg=angle,lift_mm=lift,wheel_pawl_overlap_mm3=abs(a.intersect(b).Volume()),wheel_pawl_distance_mm=a.distance(b),guide_overlap_mm3=abs(case.intersect(b).Volume()))
values=[]
for t in [0.,.8,1.05,1.1,1.2,1.3,1.4,1.51,1.6,1.7,1.8,1.9,2.]:
 r=state(t);v=test(r['output_deg']-r['head_deg'],r['lift_mm']);values.append(dict(time_s=t,**v))
 assert max(v['wheel_pawl_overlap_mm3'],v['guide_overlap_mm3'])<1e-5
faults=[test(a,0.) for a in [-1,12]]
assert all(f['wheel_pawl_overlap_mm3']>1 for f in faults)
print(faults)
p=Q/'contact.json'
if not p.exists():p.write_text(json.dumps(dict(reference_samples=values,deliberate_errors=faults),indent=2)+'\n')
