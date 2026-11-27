#!/usr/bin/env python3
from pathlib import Path
import json,os
os.environ.setdefault('MPLCONFIGDIR','/tmp/sa46_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
r=Path(__file__).resolve().parents[1];a=json.loads((r/'assessment.json').read_text());names=[];gaps=[];p95=[];nees=[];wait=[];move=[]
for g in ('final','impaired'):
 for name,t in a[g]['runs'].items():
  s=t['summary'];names.append(('N ' if g=='final' else 'I ')+name);gaps.append(min([*s['dynamic_gap_estimate_m'].values(),s['minimum_wall_gap_estimate_m']]))
  p95.append(s['solve_p95_s']*1000);nees.append(s['matched_nees_95_coverage']*100)
  b=t['acceptance_split']['buckets'];wait.append((b['waiting']['acceptance_fraction'] or 0)*100);move.append((b['moving']['acceptance_fraction'] or 0)*100)
fig,axes=plt.subplots(4,1,figsize=(13,10),sharex=True,layout='constrained');x=np.arange(len(names))
for ax,values,label,threshold in zip(axes[:3],[gaps,p95,nees],['Minimum gap estimate (m)','Solve P95 (ms)','Matched NEES95 coverage (%)'],[.02,150,90]):
 ax.bar(x,values,color='#287d95');ax.axhline(threshold,color='#b82731',ls='--',lw=1.1,label=f'Hard gate {threshold:g}');ax.set_ylabel(label);ax.grid(axis='y',alpha=.2);ax.legend(fontsize=8,loc='upper right')
axes[2].set_ylim(0,108)
axes[3].bar(x-.18,wait,.36,label='Waiting: |v| < .05',color='#e39343');axes[3].bar(x+.18,move,.36,label='Moving: |v| >= .05',color='#397d62');axes[3].set_ylim(0,108);axes[3].set_ylabel('Diagnostic acceptance (%)');axes[3].legend(fontsize=8,loc='lower right');axes[3].grid(axis='y',alpha=.2)
axes[-1].set_xticks(x,names,rotation=55,ha='right',fontsize=8);fig.suptitle('scene1 final validation | whole-horizon reserve, two-hit confirmation, four-point fit')
(r/'figures').mkdir(exist_ok=True);fig.savefig(r/'figures/trials.png',dpi=160);plt.close(fig)
