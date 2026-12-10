#!/usr/bin/env python3
import os,sys,json,csv,hashlib,subprocess,importlib.util
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1';sys.dont_write_bytecode=True
from pathlib import Path
import numpy as np
from PIL import Image
O=Path(__file__).resolve().parent;ROOT=O.parents[1]
spec=importlib.util.spec_from_file_location('audit74',O/'study_replay.py');audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)
frames=audit.select(); assert len(frames)==120
assert len({x[0]['trial_id'] for x in frames})==24
assert all(abs(q['state_stamp']-res[q['plan_id']]['state_stamp'])<1e-9 for cell,q,res,_ in frames)
checks=json.loads((O/'replay_fidelity.json').read_text());ce=max(x['max_cost_error'] for x in checks);te=max(x['max_theta_error'] for x in checks);assert len(checks)>=10 and ce<1e-9 and te<1e-9
mc=[];direction=[]
for cell,q,res,off in frames[::12][:10]:
 caps=[audit.capture(cell,q,res,variant=variant,weight=0. if variant=='no_srm' else 2.,solve=False) for variant in ('adaptive','theta0','theta5','no_srm')]
 hashes=[hashlib.sha256(np.ascontiguousarray(c['problem'].context.samples).tobytes()).hexdigest() for c in caps];assert len(set(hashes))==1;mc.append(hashes[0])
 c=caps[0];p=c['problem'];x=c['x0'];g=p.evaluate(x)['gradient'];rng=np.random.default_rng(2026);v=rng.normal(size=len(x));v/=np.linalg.norm(v);h=1e-6;num=(p.evaluate(x+h*v)['objective']-p.evaluate(x-h*v)['objective'])/(2*h);error=abs(num-np.dot(g,v));direction.append(float(error));assert error<1e-3*(1+abs(num))
rawcounts={}
for phase,n in [('a',480),('b',1008),('d',240)]:
 rows=[json.loads(line) for line in (O/f'study_{phase}_raw.jsonl').open()];assert len(rows)==n;rawcounts[phase]=len(rows)
 for r in rows:
  assert all(np.isfinite(x) for part in ('initial','solution') for x in r[part].values())
counts={}
for name in ('study_a_same_state_audit.csv','study_b_lambda_r_sweep.csv','study_b_sigma_ref_sweep.csv','study_c_horizon_collapse.csv','study_d_compute_benchmark.csv'):
 with (O/name).open() as f:counts[name]=sum(1 for _ in csv.DictReader(f))
 assert counts[name]>0
assert counts['study_a_same_state_audit.csv']==960 and counts['study_b_lambda_r_sweep.csv']==21 and counts['study_b_sigma_ref_sweep.csv']==20 and counts['study_c_horizon_collapse.csv']==80 and counts['study_d_compute_benchmark.csv']==16
images={}
for n in ('fig1_srm_gradient_share_and_divergence.png','fig2_lambda_r_and_sigma_ref_sensitivity.png','fig3_horizon_spectral_collapse_and_compute.png'):
 with Image.open(O/'figures'/n) as img:
  img.verify()
 with Image.open(O/'figures'/n) as img:images[n]=list(img.size);assert min(img.size)>0
tracked=subprocess.run(['git','diff','--stat','HEAD','--'],cwd=ROOT,text=True,capture_output=True,check=True).stdout;assert not tracked.strip()
obj={'status':'passed','baseline_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),'tracked_diff_stat':tracked,'mainline_solver_path':str(Path(audit.integration.solver.__file__).resolve()),'request_result_stamp_mismatch_count':0,'selected_frames':len(frames),'matched_cells':24,'replay_fidelity_count':len(checks),'max_objective_component_absolute_error':ce,'max_theta_absolute_error':te,'matched_mc_hash_count':len(mc),'directional_gradient_checks':len(direction),'max_directional_gradient_absolute_error':max(direction),'finite_gradient_norms':True,'raw_solve_counts':rawcounts,'csv_row_counts':counts,'png_dimensions':images,'note':'Timing is host-specific; replay disables online deadline and forces common SLSQP x0 after solver-specific candidate setup.'}
(O/'verification.json').write_text(json.dumps(obj,indent=2)+'\n');print(json.dumps(obj,indent=2))
