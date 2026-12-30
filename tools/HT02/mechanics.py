"""HT02 dimension-explicit scenario generators. SI units in outputs. All cases hypothetical."""
import math
# Record labels are namespaced by equation. C01 is the central example.
functions={
 'translation_energy': ('E = m v² / 2','energy_J','Translating head or shank estimate. Mass is inferred from CAD volume and assigned density. Handle rotation and losses are outside the model.','v2'),
 'payload_moment':('M = m g l','moment_Nm','Payload only. Horizontal projection to the load is assumed. Excludes tool weight and accelerations.','sci3'),
 'input_torque':('T = F r sin(a)','moment_Nm','Perpendicular input at an assumed effective grip radius or arm. The example does not prescribe torque.','sci3'),
 'force_ratio':('R = F a / b','one_contact_N','One ideal lever. Arms are perpendicular distances to the pivot. Pivot friction, elasticity and loss of grip are omitted.','sci0'),
 'adapter':('T_i = T_t L / (L + e cos(a))','indication_Nm','Static crowfoot extension at the assumed grip station. Aligned forward is zero radians. Verify calibration instructions for actual use.','wsafe1'),
 'thread':('x = n p','advance_m','Single-start thread turning freely. Rigid substrates and no preload. The input is a turn count.','mt0'),
 'wedge':('F_s = F / (2 tan(a/2))','one_side_N','Comparison wedge with symmetric rigid faces, frictionless. A single-bevel or curved profile is only compared to this idealisation. No cutting force is predicted.','sci0'),
 'intervals':('N = l / p','nominal_intervals','Nominal contact span divided by pitch. Position of the first tooth and side set change contact.','blade4'),
 'contact':('P = F / A','mean_Pa','Uniform pressure over an assumed finite projected area. Actual contact shape, penetration and fracture are outside this model.','force2'),
 'expansion':('dL = a L dT','length_change_m','Uniform free expansion along the long axis of the scale. Assumed linear coefficient. Workpiece expansion excluded.','temp0'),
 'slope':('h = L tan(a)','rise_m','Horizontal comparison span and prescribed small tilt. No vial calibration implied.','measure2'),
 'column':('dP = rho g h','pressure_Pa','Static water, equal open surface pressure and uniform density. Positive gauge pressure at depth h.','pres0'),
 'strip':('I = b t³ / 12','second_moment_m4','Rectangular comparison section using envelope width and plate gauge. Ignores notches, slots, bevels and tension.','sol0'),
 'bearing_ring':('P = F / [pi (D² - d²) / 4]','mean_Pa','Full annular contact with even compression. The mating surfaces and edge fillets change real pressure.','force2')
}
def evaluate(k,p):
 if k=='translation_energy':return .5*p['mass_kg']*p['speed_m_s']**2
 if k=='payload_moment':return p['payload_kg']*p['gravity_m_s2']*p['arm_m']
 if k=='input_torque':return p['force_N']*p['arm_m']*math.sin(p['angle_rad'])
 if k=='force_ratio':return p['hand_N']*p['hand_arm_m']/p['contact_arm_m']
 if k=='adapter':return p['target_Nm']*p['handle_m']/(p['handle_m']+p['offset_m']*math.cos(p['angle_rad']))
 if k=='thread':return p['turns']*p['pitch_m']
 if k=='wedge':return p['axial_N']/(2*math.tan(p['included_rad']/2))
 if k=='intervals':return p['span_m']/p['pitch_m']
 if k=='contact':return p['force_N']/p['patch_m2']
 if k=='expansion':return p['alpha_per_K']*p['length_m']*p['change_K']
 if k=='slope':return p['span_m']*math.tan(p['angle_rad'])
 if k=='column':return p['density_kg_m3']*p['gravity_m_s2']*p['depth_m']
 if k=='strip':return p['width_m']*p['thickness_m']**3/12
 if k=='bearing_ring':return 4*p['force_N']/(math.pi*(p['outer_m']**2-p['inner_m']**2))
 raise KeyError(k)
def cases(m,r):
 k=m['id'];d=m['dims'];g=r['group'];pieces=m['parts']
 length=(m['bounds_mm'][1][0]-m['bounds_mm'][0][0])*.001
 def vary(key,axis,levels,origin,**fixed):
  terms=[dict(fixed,**{axis:z}) for z in levels];return key,origin,terms
 if k=='washer':
  return vary('bearing_ring','force_N',[120,240,480],['outer_m','inner_m'],outer_m=d['outside_mm']/1e3,inner_m=d['bore_mm']/1e3)
 if k in ('crowfoot','flare_crowfoot'):
  return vary('adapter','angle_rad',[0,math.pi/4,math.pi/2,3*math.pi/4],['offset_m'],offset_m=d['offset_mm']*.001,target_Nm=15,handle_m=.25)
 if 'pitch_mm' in d:
  return vary('thread','turns',[.5,1,2,3],['pitch_m'],pitch_m=.001*d['pitch_mm'])
 if 'tpi' in d:
  return vary('intervals','span_m',[.003,.006,.012],['pitch_m'],pitch_m=.0254/d['tpi'])
 if k in ('round_shovel','square_shovel'):
  return vary('payload_moment','payload_kg',[.75,1.5,3],[],gravity_m_s2=9.81,arm_m=.45)
 if g in ('impact','woodcut','ground','nail','struck'):
  weight=next((o['mass_kg'] for o in pieces if o['name']=='head'),pieces[0]['mass_kg'])
  return vary('translation_energy','speed_m_s',[1,2,3.5],['mass_kg'],mass_kg=weight)
 if g in ('drivers','wrench'):
  arm=.013 if g=='drivers' and k!='hex_key' else (d.get('head_centres_mm',length*1000*.77)*.001 if k!='socket' else .16)
  return vary('input_torque','force_N',[15,35,55],['arm_m'] if 'head_centres_mm' in d else [],arm_m=arm,angle_rad=math.pi/2)
 if g in ('grip','shears'):
  tip=d.get('tip_station_mm',24)*.001
  return vary('force_ratio','contact_arm_m',[tip*.4,tip*.65,tip*.9],[],hand_N=32,hand_arm_m=.079 if k=='opener' else (length-tip)*.77)
 if g=='chisel':return vary('wedge','included_rad',[math.radians(a) for a in (20,25,30,35)],[],axial_N=85)
 if g=='blade' and k not in ('rotary','hacksaw_blade'):
  return vary('strip','thickness_m',[d['thickness_mm']*1e-3*j for j in (.75,1,1.25)],['width_m'],width_m=d.get('depth_mm',d['width_mm'])*1e-3)
 if k=='spirit':
  return vary('slope','angle_rad',[.0005,.001,.002],['span_m'],span_m=d['length_mm']*.001)
 if k=='hose':return vary('column','depth_m',[.05,.10,.20],[],density_kg_m3=1000,gravity_m_s2=9.81)
 if k in ('rule','square'):
  return vary('expansion','change_K',[-10,10,25],['length_m'],length_m=d['length_mm']*.001,alpha_per_K=12e-6)
 return vary('contact','force_N',[.2,.5,1],[],patch_m2=.0000002 if g=='needle' else .000001)
