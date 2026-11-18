"""Plot observed forward estimates; retain signed values and timestamps."""
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parent
for name in ('turn90','turn180'):
    rows=list(csv.DictReader((ROOT/name/'odom.csv').open()))
    t=[];diff=[];direct=[];avg=[];omega=[]
    first=float(rows[0]['stamp'])
    for a,b in zip(rows,rows[1:]):
        dt=float(b['stamp'])-float(a['stamp'])
        if not 0<dt<=.2:continue
        y=float(b['yaw']);c,s=math.cos(y),math.sin(y)
        t.append(float(b['stamp'])-first)
        diff.append((c*(float(b['x'])-float(a['x']))+s*(float(b['y'])-float(a['y'])))/dt)
        direct.append(c*float(b['vx'])+s*float(b['vy']))
        avg.append(c*(float(a['vx'])+float(b['vx']))/2+s*(float(a['vy'])+float(b['vy']))/2)
        omega.append(float(b['omega']))
    fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
    axes[0].plot(t,diff,label='position difference',lw=.9)
    axes[0].plot(t,direct,label='world velocity projection',lw=.8,alpha=.75)
    axes[0].plot(t,avg,label='interval endpoint velocity mean',lw=.8,alpha=.7)
    axes[0].axhline(-.0005,color='red',ls='--',lw=.8,label='reverse rejection threshold')
    axes[0].set_ylabel('forward speed (m/s)');axes[0].legend(fontsize=8);axes[0].grid()
    axes[1].plot(t,omega);axes[1].set(xlabel='simulation time (s)',ylabel='yaw rate (rad/s)');axes[1].grid()
    fig.tight_layout();fig.savefig(ROOT/name/'forward_velocity.png',dpi=150);plt.close(fig)
