"""Plot position tracking and clearance along independently replanned paths."""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from score import aligned,index,map_path

folder=Path(sys.argv[1])
fig,axs=plt.subplots(3,2,figsize=(12,6.8),sharex=True)
fig.subplots_adjust(left=.135,right=.965,top=.78,bottom=.16,hspace=.32,wspace=.17)
fig.patch.set_facecolor('#fafafa')
fig.text(.047,.92,'EGO-Planner   /   Obstacle navigation',size=20,weight='bold',color='#182d43')
fig.text(.047,.872,'Map 1    •    50 ± 25 ms requested delay    •    4 m/s planner setting    •    3 separate runs',size=11,color='#45627b')
for i,(method,title) in enumerate([('raw','Raw'),('kf10','KF10'),('kf10+lp','KF10 + LP')]):
    path=folder/('s1_d50_'+method)
    od,c,e=aligned(path)
    tree=index(map_path(path))
    t=c[:,0]-c[0,0]
    axs[i,0].plot(t,e*100,lw=1.2,color='#315e99')
    axs[i,0].text(.97,.84,'RMSE %.1f cm'%(100*np.sqrt(np.mean(e**2))),transform=axs[i,0].transAxes,
                  ha='right',size=9,weight='bold',color='#19395f',bbox=dict(fc='white',ec='none',alpha=.8))
    axs[i,0].set_ylabel(title,rotation=0,labelpad=15,ha='right',va='center',weight='bold',color='#182d43')
    d=100*tree.query(od[:,1:4])[0]
    time=od[:,0]-c[0,0]
    ax=axs[i,1]
    ax.axhspan(0,20,color='#fce7df')
    ax.axhline(20,color='#cf532d',ls='--',lw=.9)
    ax.plot(time,d,color='#0c786e',lw=.95)
    ax.fill_between(time,d,20,where=d<20,color='#cc4e28')
    for j,axis in enumerate(axs[i]):
        axis.grid(color='#dce2e8',lw=.45)
        axis.set_axisbelow(True)
        axis.spines[:].set_visible(False)
        axis.set_ylim(0, 180 if j==0 else 110)
        axis.tick_params(length=0,pad=5,labelsize=9,colors='#4f6275')
        axis.set_xlim(0,38)
for ax,title in zip(axs[0],['3D tracking error  (cm)','Distance to closest obstacle point  (cm)']):
    ax.set_title(title,loc='left',pad=10,weight='bold',color='#182d43',size=11)
for ax in axs[-1]:
    ax.set_xlabel('Time from first command  (s)',size=10,color='#40566a',labelpad=6)
fig.text(.046,.036,'Shading marks distances below a 20 cm test radius. The simulator has no obstacle contact dynamics.',size=10,color='#536679')
fig.savefig(Path(__file__).parent/'results'/'traces.png',dpi=155)
