import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
O=Path(__file__).resolve().parent
rows=list(csv.DictReader((O/'part1_summary.csv').open()));vs=['adaptive','theta0','theta5','no_srm'];colors=['#1570a6','#e88924','#7c57a0','#a13d45'];fig,axs=plt.subplots(2,3,figsize=(15,9),constrained_layout=True)
for i,s in enumerate(['occlusion_recapture_close','heterogeneous_dual']):
 block=[r for r in rows if r['scenario']==s and r.get('arrival_s_mean')]
 def vector(r):return (float(r['arrival_s_mean']),-float(r['min_circle_gap_m_mean']),float(r['posthoc_risk_integral_mean']))
 frontier=[r for r in block if not any(all(a<=b for a,b in zip(vector(q),vector(r))) and any(a<b for a,b in zip(vector(q),vector(r))) for q in block if q is not r)]
 for v,c in zip(vs,colors):
  data=sorted((r for r in rows if r['scenario']==s and r['variant']==v),key=lambda r:float(r['lambda_r']))
  def vals(k):return [float(x[k+'_mean']) if x.get(k+'_mean') else np.nan for x in data]
  x=vals('arrival_s')
  for j,m in enumerate(['min_circle_gap_m','posthoc_risk_integral']):
   ax=axs[i,j];ax.plot(x,vals(m),'-o',color=c,label=v)
   for xx,yy,r in zip(x,vals(m),data):ax.annotate('λ='+str(int(float(r['lambda_r']))),(xx,yy),fontsize=8,xytext=(3,4),textcoords='offset points')
  ax=axs[i,2];w=.18;xs=np.arange(3)+(vs.index(v)-1.5)*w;ax.bar(xs,vals('safe_arrival'),width=w,color=c,label=v)
 for r in frontier:
  for j,m in enumerate(['min_circle_gap_m','posthoc_risk_integral']):axs[i,j].scatter([float(r['arrival_s_mean'])],[float(r[m+'_mean'])],marker='*',s=130,facecolors='none',edgecolors='black',zorder=5)
 for j,y in enumerate(['Mean minimum gap (m)','Mean integrated risk','Safe-arrival fraction']):
  axs[i,j].set_ylabel(y);axs[i,j].grid(alpha=.2);axs[i,j].set_title(s.replace('_',' '));axs[i,j].set_xlabel('Mean arrival among arrivals (s)' if j<2 else 'Risk weight λ');
 axs[i,2].set_xticks(range(3),['2','5','10']);axs[i,2].set_ylim(0,1.05)
axs[0,0].legend();fig.suptitle('45 s safety and efficiency: stars = aggregate 3-objective nondominated cells; arrival means exclude timeouts');(O/'figures').mkdir(exist_ok=True);fig.savefig(O/'figures/fig1_uncensored_pareto_frontier.png',dpi=220)
