"""Intentional out-of-range negative sample. This is not a commanded pose."""
from verify_motion import read,M,adjust,output
s=read(M/'assembly_full.step')
v=abs(adjust(s[7],'handle',79).intersect(adjust(s[9],'arm',79)).Volume())
assert 5<v<5.2
output('excluded_pose.json',dict(handle_deg=79,within_commanded_motion=False,collision=True,mask_ids=[8,10],common_volume_mm3=v,reason='Handle heel intersects the arm. Only 0 to 75 degrees is used in the commanded motion. No opening limiter is modelled.'))
