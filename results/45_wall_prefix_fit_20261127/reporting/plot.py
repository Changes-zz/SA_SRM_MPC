#!/usr/bin/env python3
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
r=Path(__file__).resolve().parents[1];a=json.loads((r/'assessment.json').read_text())
names=[];adoption=[];gaps=[];p95=[];colors=[]
for group in ('final','impaired'):
 for name,s in a[group]['runs'].items():
  names.append(('N ' if group=='final' else 'I ')+name.split('/')[-1]);adoption.append(s['acceptance']*100)
  gaps.append(min([*s['dynamic_gaps'].values(),s['wall_gap']]));p95.append(s['p95']*1000)
  colors.append('#287d95' if group=='final' else '#e39343')
fig,axes=plt.subplots(3,1,figsize=(13,8),sharex=True,layout='constrained')
for ax,values,label,threshold in zip(axes,[adoption,gaps,p95],['Accepted results (%)','Minimum gap estimate (m)','Solve P95 (ms)'],[90,.02,150]):
 ax.bar(range(len(names)),values,color=colors)
 ax.axhline(threshold,color='#b82731',ls='--',lw=1.2,label=f'Criterion {threshold:g}')
 ax.set_ylabel(label);ax.grid(axis='y',alpha=.2);ax.legend(loc='upper right',fontsize=8)
axes[0].set_ylim(0,105);axes[1].axhline(0,color='black',lw=.6)
axes[-1].set_xticks(range(len(names)),names,rotation=55,ha='right',fontsize=8)
fig.suptitle('scene1: executable-prefix reserve and sparse-circle fit | N: nominal, I: impaired')
(r/'figures').mkdir(exist_ok=True);fig.savefig(r/'figures/trials.png',dpi=160);plt.close(fig)
