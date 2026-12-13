"""Compare two ROS maps at the same requested odometry delay."""
from pathlib import Path
from csv import DictReader
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

out=Path(__file__).parent/'results'
with (out/'navigation.csv').open() as stream:
    runs={(int(r['seed']),r['mode']):r for r in DictReader(stream) if r['delay']=='50'}
methods=['raw','cv','kf10','kf10+lp','multi','multi+lp']
labels=['Raw','CV','KF10','KF10 + LP','Multi','Multi + LP']
fig,axs=plt.subplots(1,2,figsize=(11,5.5))
fig.subplots_adjust(left=.15,right=.955,bottom=.20,top=.74,wspace=.18)
fig.patch.set_facecolor('#f9fafb')
fig.text(.041,.90,'Tracking error and obstacle clearance',size=20,weight='bold',color='#182d43')
fig.text(.041,.83,'ROS 1   /   EGO-Planner   /   50 ± 25 ms injected delay   /   one run per method and map',size=11,color='#536679')
for j,(ax,field,title) in enumerate(zip(axs,['rmse_cm','min_cm'],['3D tracking RMSE (cm)     ↓','Minimum point distance (cm)     ↑'])):
    for seed,color,offset in [(1,'#275395',.17),(2,'#047d72',-.17)]:
        vals=[float(runs[seed,m][field]) for m in methods]
        y=np.arange(len(methods))[::-1]+offset
        ax.barh(y,vals,.27,color=color,label='Map '+str(seed))
        for i,(yy,v) in enumerate(zip(y,vals)):
            mark='' if runs[seed,methods[i]]['strict']=='True' else '*'
            if float(runs[seed,methods[i]]['distance_ratio'])<.90: mark+='†'
            ax.text(v+.4,yy,'%.1f%s'%(v,mark),color=color,va='center',size=9,weight='bold')
    if j==1:
        ax.axvline(20,ls='--',color='#b75034',lw=1.2)
        ax.text(20.35,2.5,'20 cm test radius',va='center',color='#b75034',rotation=90,size=9)
    ax.set_title(title,fontsize=12,loc='left',color='#182d43',weight='bold',pad=12)
    ax.set_yticks(np.arange(len(methods))[::-1],labels if j==0 else ['']*len(labels),weight='bold')
    ax.set_ylim(-.5,5.5)
    ax.set_xlim(0,max(43 if j==0 else 23,1.2*max(float(r[field]) for r in runs.values())))
    ax.set_axisbelow(True)
    ax.grid(axis='x',color='#e2e7ed',lw=.6)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0,pad=6,colors='#40566a')
axs[0].legend(loc='upper left',bbox_to_anchor=(-.31,-.13),ncol=2,frameon=False)
fig.text(.37,.072,'* Strict finish missed.     † Timing mismatch (distance ratio < 0.90).',size=10,color='#536679')
fig.savefig(out/'comparison.png',dpi=165)
