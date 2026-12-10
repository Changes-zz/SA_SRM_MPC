"""Audit delivered media and confirm the formal evidence was untouched by recording."""
from pathlib import Path
import json,sys
import yaml
from prepare import OUT,ROOT,PROFILE,SCENES,save,sha,source_hashes,protected

def main():
 manifest=json.loads((OUT/'videos_manifest.json').read_text());checks=[];errors=[]
 media_costs=json.loads((OUT/'media_cost_recomputation.json').read_text())
 def check(ok,label):
  if not ok:errors.append(label)
 check(media_costs['passed'] and media_costs['trials']==8,'Display all-frame cost reconstruction')
 check(len(manifest)==4 and {v['scene'] for v in manifest}==set(SCENES),'Four scene comparisons')
 frozen=json.loads((OUT/'frozen_source_sha256.json').read_text())
 check(source_hashes()==frozen,'Frozen controller source unchanged')
 check(protected()==json.loads((OUT/'protected_sha256.json').read_text()),'Protected main unchanged')
 formal=json.loads((OUT/'verification.json').read_text())
 for r in formal['receipts']:
  d=OUT/r['trial']
  check(sha(d/'controller.jsonl')==r['controller_sha256'] and sha(d/'recording.jsonl')==r['recording_sha256'],r['trial']+' formal raw trace changed')
 for scene in SCENES:
  for profile in ('uniform_2.0s',PROFILE):
   d=OUT/'media_runs'/profile/scene;cfg=yaml.safe_load((d/f'{scene}_recording.rviz').read_text());stats=json.loads((d/'recording.json').read_text())
   displays=cfg['Visualization Manager']['Displays']
   check(all(not x['Enabled'] for x in displays if x.get('Name')=='MPC cost breakdown'),scene+profile+' floating cost disabled')
   check(any(x.get('Class')=='sa_srm_mpc_rviz/CostHUD' and x['Enabled'] for x in displays),scene+profile+' native HUD enabled')
   check(json.loads((d/'controller_source_sha256.json').read_text())==frozen,scene+profile+' controller digest')
   check(stats['media']['streams'][0]['width']==1920 and stats['media']['streams'][0]['height']==1080,scene+profile+' native1080p')
   check((d/'rviz_hud_preview.png').stat().st_size>0,scene+profile+' captured preview')
   ev=[json.loads(x) for x in (d/'controller.jsonl').open()];results={x['plan_id']:x for x in ev if x['event']=='result'}
   trace_end=[x for x in ev if x['event']=='trace_end'];check(bool(trace_end) and trace_end[-1]['dropped']==0,scene+profile+' no dropped trace')
   bridge_count=None
   if profile==PROFILE:
    messages=[json.loads(x) for x in (d/'hud_receipts.jsonl').open()];bridge_count=len(messages)
    check(bool(messages),scene+' live nonuniform HUD messages')
    for m in messages:
     check(m['dt_schedule']==[.1]*8+[.2]*12 and m['N']==20 and m['T']==3.2 and m['dt']==.1,scene+' HUD schedule')
     e=results.get(m['plan_id']);check(e is not None and e['costs']==m['raw'] and e['accepted']==m['accepted'],scene+' HUD actual result')
   checks.append(dict(scene=scene,profile=profile,goal_reached=bool(stats['goal_reached']),result_frames=len(results),
    nonuniform_hud_messages=bridge_count,controller_sha256=sha(d/'controller.jsonl'),preview_sha256=sha(d/'rviz_hud_preview.png'),
    rviz_config_sha256=sha(d/f'{scene}_recording.rviz'),formal_trial=False))
 for m in manifest:
  check(sha(Path(m['path']))==m['sha256'],m['scene']+' output movie digest')
  check(m['whole_stream_decode_passed'],m['scene']+' entire stream decoded')
 display=OUT/'media_install/sa_srm_mpc_rviz/lib/libmpc_cost_hud.so'
 result=dict(passed=not errors,errors=errors,comparisons=4,independent_display_runs=8,formal_matrix_unchanged=True,
  formal_result_frames=sum(r['result_frames'] for r in formal['receipts']),receipts=checks,
  display_cost_recomputation_passed=media_costs['passed'],display_cost_frames=media_costs['checked_frames'],display_library_sha256=sha(display),isolated_display_install=str(display.parent.parent),
  user_instruction=json.loads((OUT/'video_user_instruction.json').read_text()),
  retained_preflights=['media_startup_failure','media_layout_preview'],
  limitations=['Separate new display runs are not formal acceptance trials or historical58 original video.',
   'First-request alignment is approximate, not framewise paired.',
   'Earlier completed side freezes at final frame until the longer side ends.'])
 save(OUT/'media_verification.json',result);print('Media verification:',result['passed'],'errors:',len(errors));return result
if __name__=='__main__':sys.exit(0 if main()['passed'] else 1)
