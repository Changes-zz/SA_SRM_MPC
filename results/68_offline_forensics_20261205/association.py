import json, math
from pathlib import Path
import numpy as np
P=Path(__file__).parent;B=P.parent/'67_statistical_eval_framework_20261204'; incidents=json.loads((P/'incidents.json').read_text());out=[]
for c in incidents:
 p=B/'trials'/f"{c['scenario']}_seed{c['seed']:02d}_nominal";truth=[]
 for l in (p/'recording.jsonl').open():
  x=json.loads(l)
  if x.get('type')=='truth' and x.get('id')==c['closest']['id']:truth.append(x)
 truth.sort(key=lambda x:x['stamp']);ts=np.array([x['stamp'] for x in truth]); xy=np.array([x['position'][:2] for x in truth]); requests=[]
 for l in (p/'controller.jsonl').open():
  q=json.loads(l)
  if q.get('event')!='request' or abs(q['ros']-c['closest']['stamp'])>1:continue
  t=q['ros'];i=np.searchsorted(ts,t)
  if i==0 or i==len(ts) or ts[i]-ts[i-1]>.25:continue
  pos=xy[i-1]+(xy[i]-xy[i-1])*(t-ts[i-1])/(ts[i]-ts[i-1]);dist=lambda z:float(np.linalg.norm(pos-np.array(z[:2])))
  dyn=min((dist(o['mean']) for o in q.get('obstacles',[]) if len(o.get('mean',[]))>=2),default=None);sta=min((dist(o) for o in q.get('static_obstacles',[])),default=None)
  requests.append(dict(stamp=t,nearest_dynamic_m=dyn,nearest_static_m=sta,dynamic_match_035=dyn is not None and dyn<.35,static_match_035=sta is not None and sta<.35))
 out.append(dict(scenario=c['scenario'],seed=c['seed'],target=c['closest']['id'],window_s=1.,requests=len(requests),dynamic_match=sum(x['dynamic_match_035'] for x in requests),static_match=sum(x['static_match_035'] for x in requests),rows=requests))
(P/'incident_association.json').write_text(json.dumps(out,indent=2));
for x in out:print(x['scenario'],x['seed'],x['requests'],x['dynamic_match'],x['static_match'])
