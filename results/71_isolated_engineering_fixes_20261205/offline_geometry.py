"""All raw-scan geometry replay using recorded online track partitions (no truth in geometry)."""
from pathlib import Path
import sys
P=Path(__file__).resolve().parent;sys.path[:0]=[str(P/'experiment_src'),str(P.parents[1])]
import json,time,math
from types import SimpleNamespace as N
import numpy as np
from sa_srm_mpc_ros.lidar_obstacle_bridge import discretize_segments
from sa_srm_mpc_ros.lidar_scene_policy import wall_supported_circle_indices,dynamic_supported_static_indices,select_scene_obstacles
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
B=P.parent/'67_statistical_eval_framework_20261204'
NAMES=['crossing_seed03_nominal','mixed_seed08_nominal','dual_seed02_nominal','dual_seed06_nominal']
def save(name,v): (P/name).write_text(json.dumps(v,indent=2,allow_nan=False,default=lambda x:x.item() if isinstance(x,np.generic) else x.tolist())+'\n')
def segment_objects(segments):return [N(first_point=N(x=a[0],y=a[1]),last_point=N(x=b[0],y=b[1])) for a,b in segments]
def static_scene(raw,scene,spacing):
 segments=raw['segment_endpoints'];circles=[(c[0],c[1],max(c[2:])) for c in raw['circles']]
 walls=wall_supported_circle_indices(circles,segments,raw['sensor_world'][:2]);wall_circles=[circles[i] for i in walls]
 dynamic=scene.get('obstacles',[]) if scene else []
 dupc,dups=dynamic_supported_static_indices(wall_circles,segments,dynamic,raw['stamp'])
 static=discretize_segments(segment_objects([s for i,s in enumerate(segments) if i not in dups]),spacing)
 static.extend(c for i,c in enumerate(wall_circles) if i not in dupc)
 # Keep recorded independently classified circles verbatim; slow tracks never erase them.
 for o in scene.get('static_track_estimates',[]) if scene else []:
  candidates=[c for c in scene['static_obstacles'] if np.linalg.norm(np.array(c[:2])-o['mean'][:2])<.03]
  if candidates:static.append(min(candidates,key=lambda c:np.linalg.norm(np.array(c[:2])-o['mean'][:2])))
  else:
   cov=np.array(o['covariance']);static.append([*o['mean'][:2],o['radius']+.3*np.sqrt(max(0.,np.linalg.eigvalsh(cov[:2,:2])[-1]))+.012])
 return static,dups

def run():
 reports=[];targets={};data={}
 for name in NAMES:
  d=B/'trials'/name;rows=[json.loads(l) for l in (d/'recording.jsonl').open()];raws=[x for x in rows if x['type']=='raw'];scenes={round(x['stamp'],6):x for x in rows if x['type']=='scene' and x.get('valid')};qs={x['plan_id']:x for x in (json.loads(l) for l in (d/'controller.jsonl').open()) if x.get('event')=='request'};data[name]=(raws,scenes,qs)
  for spacing in (.35,.4):
   maximum=-1e9;cap={48:0,64:0};maxnear=0;missing=0;segmentcount=0;pointcount=0
   for raw in raws:
    seg=raw['segment_endpoints'];discs=np.array(discretize_segments(segment_objects(seg),spacing));segmentcount+=len(seg)
    if len(seg):
     points=np.concatenate([np.linspace(a,b,50) for a,b in seg]);pointcount+=len(points)
     # Chunk to bound memory; use all emitted discs before ordinary ROI selection.
     for part in np.array_split(points,max(1,math.ceil(len(points)/500))):
      uncovered=np.min(np.linalg.norm(part[:,None,:]-discs[None,:,:2],axis=-1)-discs[None,:,2],axis=1)
      maximum=max(maximum,float(np.max(uncovered)))
    scene=scenes.get(round(raw['stamp'],6));missing+=scene is None
    static,_=static_scene(raw,scene,spacing);sensor=np.array(raw['sensor_world'][:2]);near=sum(np.linalg.norm(np.array(c[:2])-sensor)<=2.3 for c in static);maxnear=max(maxnear,near)
    for limit in cap:cap[limit]=max(cap[limit],max(0,near-limit))
   reports.append(dict(trial=name,spacing=spacing,scans=len(raws),segments=segmentcount,sampled_points=pointcount,max_uncovered_distance_m=maximum,max_static_in_roi=maxnear,capacity_omitted_max=cap,raw_without_valid_scene_same_stamp=missing))
  print('geometry',name,flush=True)
 # Exact historical requests used by the spec.
 for name,i in [('crossing_seed03_nominal',162),('mixed_seed08_nominal',150),('mixed_seed08_nominal',219)]:
  raws,scenes,qs=data[name];q=qs[i];stamp=q['obstacles'][0]['stamp'] if q['obstacles'] else q['ros'];raw=min(raws,key=lambda x:abs(x['stamp']-stamp));scene=scenes.get(round(raw['stamp'],6));out={}
  for spacing in (.35,.4):
   static,dups=static_scene(raw,scene,spacing);selected=[c for c in static if np.linalg.norm(np.array(c[:2])-raw['sensor_world'][:2])<=2.3]
   gap=min((np.linalg.norm(np.array(c[:2])-q['state'][:2])-.3-c[2] for c in selected),default=1e6)
   out[str(spacing)]=dict(static_gap=float(gap),segment_discs_max_radius=max(c[2] for c in discretize_segments(segment_objects(raw['segment_endpoints']),spacing)),duplicate_segments=dups)
  targets[name+':'+str(i)]=dict(raw_stamp=raw['stamp'],request_ros=q['ros'],values=out)
 # Larger-scene solve benchmark, original 85ms deadline and all physical guards.
 durations=[];bench=[]
 for name,(raws,scenes,qs) in data.items():
  ids=sorted(qs);chosen=[ids[int(v)] for v in np.linspace(0,len(ids)-1,12)]
  for i in chosen:
   q=qs[i];stamp=q['obstacles'][0]['stamp'] if q['obstacles'] else q['ros'];raw=min(raws,key=lambda x:abs(x['stamp']-stamp));static,_=static_scene(raw,scenes.get(round(raw['stamp'],6)),.4);static=[c for c in static if np.linalg.norm(np.array(c[:2])-raw['sensor_world'][:2])<=2.3]
   engine=ShadowEngine(P/'configs/71_fixed/integration_config.yaml');start=time.perf_counter()
   result=engine.solve(dict(state=q['state'],stamp=q['state_stamp'],goal=q['goal'],previous=q['previous'],speed_limit=q['speed_limit'],static_obstacles=static,stamp_basis='lidar_scan',expected_acceleration_std=.4,fixed_frame='world',obstacles=q['obstacles'],seed=20261032+i,solve_budget=.085))
   elapsed=(time.perf_counter()-start)*1000;durations.append(elapsed);bench.append(dict(trial=name,plan_id=i,nstatic=len(static),elapsed_ms=elapsed,status=result['status'],accepted=result['accepted']))
 # Redundant coincident-disc stress: retains every actual disc, changes no safety floor.
 stress=[]
 representative=max(bench,key=lambda x:x['nstatic'])
 raws,scenes,qs=data[representative['trial']];q=qs[representative['plan_id']]
 raw=min(raws,key=lambda x:abs(x['stamp']-(q['obstacles'][0]['stamp'] if q['obstacles'] else q['ros'])))
 original,_=static_scene(raw,scenes.get(round(raw['stamp'],6)),.4)
 original=[c for c in original if np.linalg.norm(np.array(c[:2])-raw['sensor_world'][:2])<=2.3]
 for nstatic in (25,35,45):
  enlarged=original+[original[i%len(original)] for i in range(nstatic-len(original))]
  assert len(enlarged)==nstatic
  for repetition in range(5):
   engine=ShadowEngine(P/'configs/71_fixed/integration_config.yaml');start=time.perf_counter()
   r=engine.solve(dict(state=q['state'],stamp=q['state_stamp'],goal=q['goal'],previous=q['previous'],speed_limit=q['speed_limit'],static_obstacles=enlarged,stamp_basis='lidar_scan',expected_acceleration_std=.4,fixed_frame='world',obstacles=q['obstacles'],seed=20261032+q['plan_id'],solve_budget=.085))
   stress.append(dict(nstatic=nstatic,elapsed_ms=(time.perf_counter()-start)*1000,status=r['status'],accepted=r['accepted']))
 report=dict(method='Recorded online dynamic/static track partitions, all raw endpoints; no detector refitting or simulator truth. 50-point enclosure before dedup and ROI, capacity after original 2.3m ROI. Missing scene means conservative no dynamic dedup.',replays=reports,targets=targets,solve_benchmark=bench,solve_p95_ms=float(np.quantile(durations,.95)),solve_max_ms=max(durations))
 report['enclosure_pass']=all(x['max_uncovered_distance_m']<=1e-9 for x in reports)
 report['capacity_pass']=all(x['capacity_omitted_max'][64]==0 for x in reports)
 report['corridor_pass']=targets['crossing_seed03_nominal:162']['values']['0.4']['static_gap']>=.2
 report['mixed_wall_radius_pass']=targets['mixed_seed08_nominal:150']['values']['0.4']['segment_discs_max_radius']<=.2+1e-12
 report['mixed_short_chord_pass']=5 in targets['mixed_seed08_nominal:219']['values']['0.4']['duplicate_segments']
 report['stress_benchmark']=stress
 report['stress_p95_ms']=float(np.quantile([x['elapsed_ms'] for x in stress],.95))
 report['compute_pass']=report['solve_p95_ms']<85. and report['stress_p95_ms']<85.
 report['passed']=all(report[k] for k in ['enclosure_pass','capacity_pass','corridor_pass','mixed_wall_radius_pass','mixed_short_chord_pass','compute_pass'])
 save('static_geometry_audit.json',report);print({k:v for k,v in report.items() if k.endswith('_pass') or k in ('passed','solve_p95_ms')},flush=True);return report
if __name__=='__main__':run()
