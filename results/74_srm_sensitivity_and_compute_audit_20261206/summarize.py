#!/usr/bin/env python3
import os,sys,json,csv,collections
os.environ['OPENBLAS_NUM_THREADS']='1';sys.dont_write_bytecode=True
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
O=Path(__file__).resolve().parent

def read(n):return [json.loads(x) for x in (O/n).open()]
def write(n,rows):
 with (O/n).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def dump(n,x):(O/n).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def percentile(x,p):return float(np.percentile(x,p)) if len(x) else None
def q(x):return {'median':percentile(x,50),'p90':percentile(x,90),'p95':percentile(x,95)}
def key(r):return (r['trial_id'],r['plan_id'])
def diff(a,b):
 u=np.abs(np.array(a['u0'])-b['u0']);p=np.linalg.norm(np.array(a['path'])-b['path'],axis=1);return {'du0_a':float(u[0]),'du0_omega':float(u[1]),'du0_l2':float(np.linalg.norm(u)),'dtraj_max_m':float(p.max()),'dtraj_end_m':float(p[-1])}
a=read('study_a_raw.jsonl');assert len(a)==480
lookup={(key(r),r['variant']):r for r in a}; flat=[]
for r in a:
 delta=diff(r,lookup[(key(r),'adaptive')])
 for phase in ('initial','solution'):
  flat.append({**{k:r[k] for k in ('trial_id','scenario','group','plan_id','relative_cpa_s','variant','weight','seed','solver_success','accepted','status','status8_retry','solve_ms','fallback_reason')},'phase':phase,**r[phase],**{k+'_objective_share':r[phase][k+'_cost']/(r[phase]['total_cost']+1e-12) for k in ('goal','control','weighted_risk','slack')},'slack_active':r[phase]['slack_cost']>1e-6,**delta})
write('study_a_same_state_audit.csv',flat)
asum=[]
for phase in ('initial','solution'):
 for variant in ('adaptive','theta0','theta5','no_srm'):
  for group in ('all','nominal','impaired'):
   for slack in ('all','active','free'):
    r=[x for x in flat if x['phase']==phase and x['variant']==variant and (group=='all' or x['group']==group) and (slack=='all' or x['slack_active']==(slack=='active'))]
    if not r:continue
    asum.append({'phase':phase,'variant':variant,'group':group,'slack':slack,'n':len(r),'risk_grad_share':q([x['risk_grad_share'] for x in r]),'du0_l2':q([x['du0_l2'] for x in r]),'dtraj_end_m':q([x['dtraj_end_m'] for x in r]),'du0_gt_005_fraction':float(np.mean([x['du0_l2']>.05 for x in r])),'dtraj_end_gt_005_fraction':float(np.mean([x['dtraj_end_m']>.05 for x in r])),'component_grad_median':{k:percentile([x['grad_'+k+'_norm'] for x in r],50) for k in ('goal','control','weighted_risk','slack','total')},'objective_component_share_median':{k:percentile([x[k+'_objective_share'] for x in r],50) for k in ('goal','control','weighted_risk','slack')}})
dump('study_a_summary.json',asum)
b=read('study_b_raw.jsonl');assert len(b)==48*7*3
bm={(key(r),r['weight'],r['variant']):r for r in b};brows=[]
for weight in (0.,2.,5.,10.,25.,50.,100.):
 for variant in ('adaptive','theta0','theta5'):
  rr=[r for r in b if r['weight']==weight and r['variant']==variant];free=[r for r in rr if r['solution']['slack_cost']<=1e-6]
  row={'weight':weight,'variant':variant,'n':len(rr),'slack_free_n':len(free),'risk_grad_share_median':percentile([r['solution']['risk_grad_share'] for r in rr],50),'risk_grad_share_p90':percentile([r['solution']['risk_grad_share'] for r in rr],90),'slack_free_risk_grad_share_median':percentile([r['solution']['risk_grad_share'] for r in free],50),'slack_free_risk_grad_share_p90':percentile([r['solution']['risk_grad_share'] for r in free],90),'min_clearance_median_m':percentile([r['clearance_m'] for r in rr],50),'raw_risk_cost_median':percentile([r['solution']['raw_risk_cost'] for r in rr],50),'convergence_pct':100*np.mean([r['solver_success'] for r in rr]),'accepted_pct':100*np.mean([r['accepted'] for r in rr]),'status8_retry_pct':100*np.mean([r['status8_retry'] for r in rr]),'solve_p50_ms':percentile([r['solve_ms'] for r in rr],50),'solve_p95_ms':percentile([r['solve_ms'] for r in rr],95)}
  for label,va,vb,wb in [('adaptive_vs_no_srm','adaptive','adaptive',0.),('adaptive_vs_theta0','adaptive','theta0',weight),('adaptive_vs_theta5','adaptive','theta5',weight),('theta5_vs_theta0','theta5','theta0',weight)]:
   dd=[diff(bm[(key(r),weight,va)],bm[(key(r),wb,vb)]) for r in rr]
   for metric in ('du0_l2','dtraj_end_m'):
    for p in (50,90):row[f'{label}_{metric}_p{p}']=percentile([x[metric] for x in dd],p)
  brows.append(row)
write('study_b_lambda_r_sweep.csv',brows);dump('study_b_summary.json',{'rows':brows,'sigma_ref_rows':list(csv.DictReader((O/'study_b_sigma_ref_sweep.csv').open()))})
d=read('study_d_raw.jsonl');assert len(d)==240;dm={(key(r),r['samples']):r for r in d};drows=[]
for m in (16,32,48,64):
 for scenario in ('crossing','dual','mixed','all'):
  rr=[r for r in d if r['samples']==m and (scenario=='all' or r['scenario']==scenario)];ds=[diff(r,dm[(key(r),64)]) for r in rr];err=[abs(r['solution']['raw_risk_cost']-dm[(key(r),64)]['solution']['raw_risk_cost'])/max(abs(dm[(key(r),64)]['solution']['raw_risk_cost']),1e-12) for r in rr]
  drows.append({'samples':m,'scenario':scenario,'n':len(rr),'solve_p50_ms':percentile([r['solve_ms'] for r in rr],50),'solve_p95_ms':percentile([r['solve_ms'] for r in rr],95),'solve_max_ms':max(r['solve_ms'] for r in rr),'convergence_pct':100*np.mean([r['solver_success'] for r in rr]),'accepted_pct':100*np.mean([r['accepted'] for r in rr]),'du0_l2_median':percentile([x['du0_l2'] for x in ds],50),'du0_l2_p95':percentile([x['du0_l2'] for x in ds],95),'dtraj_end_median_m':percentile([x['dtraj_end_m'] for x in ds],50),'dtraj_end_p95_m':percentile([x['dtraj_end_m'] for x in ds],95),'relative_risk_estimate_error_median':percentile(err,50),'relative_risk_estimate_error_p95':percentile(err,95)})
write('study_d_compute_benchmark.csv',drows);dump('study_d_summary.json',{'rows':drows,'timing':'Whole cold ShadowEngine setup and solve, deterministic clock disabled worker deadline; includes preprocessing and candidate guarding, excludes ROS overhead. Host is not weaker onboard hardware.'})
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
fig,ax=plt.subplots(1,2,figsize=(12,4.5));col=['#2171b5','#31a354','#e6550d','#756bb1'];labels=['Goal','Control','Risk','Slack']
for i,active in enumerate((False,True)):
 rr=[x for x in flat if x['phase']=='solution' and x['variant']=='adaptive' and x['slack_active']==active];means=[]
 for k in ('goal','control','weighted_risk','slack'):
  means.append(np.median([x['grad_'+k+'_norm']/(sum(x['grad_'+z+'_norm'] for z in ('goal','control','weighted_risk','slack'))+1e-12) for x in rr]) if rr else 0)
 for j,h in enumerate(means):ax[0].bar(i+(j-1.5)*.19,h,width=.19,color=col[j],label=labels[j] if i==0 else None)
ax[0].set_xticks([0,1],['Slack-free','Slack-active']);ax[0].set_ylabel('Median component gradient share');ax[0].legend(fontsize=8)
variants=['theta0','theta5','no_srm'];data=[[r['du0_l2'] for r in flat if r['phase']=='solution' and r['variant']==v] for v in variants]+[[r['dtraj_end_m'] for r in flat if r['phase']=='solution' and r['variant']==v] for v in variants];ax[1].boxplot(data,showfliers=False);ax[1].set_xticks(range(1,7),['θ=0','θ=5','no SRM']*2);ax[1].set_ylabel('Difference from adaptive');ax[1].set_title('First input (left) and terminal position (right)');fig.tight_layout();fig.savefig(O/'figures/fig1_srm_gradient_share_and_divergence.png',dpi=200);plt.close(fig)
fig,ax=plt.subplots(1,3,figsize=(15,4.5));ad=[r for r in brows if r['variant']=='adaptive'];ax[0].plot([r['weight'] for r in ad],[r['risk_grad_share_median'] for r in ad],marker='o',label='all');ax[0].plot([r['weight'] for r in ad],[r['slack_free_risk_grad_share_median'] for r in ad],marker='o',label='slack-free');ax[0].set(xlabel='Risk weight',ylabel='Median risk gradient share');ax[0].legend()
for label,name in [('adaptive_vs_no_srm','no SRM'),('adaptive_vs_theta0','θ=0'),('adaptive_vs_theta5','θ=5')]:ax[1].plot([r['weight'] for r in ad],[r[label+'_du0_l2_p50'] for r in ad],marker='o',label=name)
ax[1].set(xlabel='Risk weight',ylabel='Median first-input difference');a2=ax[1].twinx();a2.plot([r['weight'] for r in ad],[r['convergence_pct'] for r in ad],color='black',ls='--',label='SLSQP convergence');a2.set_ylabel('Convergence (%)');ax[1].legend(fontsize=8,loc='upper left');a2.legend(fontsize=8,loc='lower right')
sig=list(csv.DictReader((O/'study_b_sigma_ref_sweep.csv').open()))
for v in dict.fromkeys(r['variant'] for r in sig):
 rr=[r for r in sig if r['variant']==v];ax[2].plot([float(r['sigma_ref']) for r in rr],[float(r['theta_saturation_terminal_pct']) for r in rr],marker='o',label=v)
ax[2].set(xlabel='σ reference (m)',ylabel='Terminal frame saturation (%)');ax[2].legend(fontsize=8);fig.tight_layout();fig.savefig(O/'figures/fig2_lambda_r_and_sigma_ref_sensitivity.png',dpi=200);plt.close(fig)
fig,ax=plt.subplots(1,2,figsize=(12,4.5));profile=list(csv.DictReader((O/'study_c_horizon_collapse.csv').open()))
for v in dict.fromkeys(r['variant'] for r in profile):
 rr=[r for r in profile if r['variant']==v];ax[0].plot([float(r['lookahead_s']) for r in rr],[100*float(r['top_quartile_weight_mass']) for r in rr],label=v)
ax[0].axhline(71.8,color='black',ls='--',lw=1);ax[0].axhline(25,color='gray',ls=':',lw=1);ax[0].set(xlabel='Lookahead time (s)',ylabel='Top-quartile weight (%)');ax[0].legend(fontsize=8)
rr=[r for r in drows if r['scenario']=='all'];ax[1].plot([r['samples'] for r in rr],[r['solve_p50_ms'] for r in rr],marker='o',label='P50');ax[1].plot([r['samples'] for r in rr],[r['solve_p95_ms'] for r in rr],marker='o',label='P95');ax[1].set(xlabel='Monte Carlo samples M',ylabel='Cold solve wall time (ms)');a2=ax[1].twinx();a2.plot([r['samples'] for r in rr],[r['du0_l2_p95'] for r in rr],color='black',ls='--',marker='s',label='P95 Δu₀');a2.set_ylabel('P95 first-input difference');ax[1].legend(fontsize=8,loc='upper left');a2.legend(fontsize=8,loc='lower right');fig.tight_layout();fig.savefig(O/'figures/fig3_horizon_spectral_collapse_and_compute.png',dpi=200);plt.close(fig)
