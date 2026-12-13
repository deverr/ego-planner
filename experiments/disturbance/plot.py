"""Reproduce the diagnostic figure from trial and summary tables."""
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import numpy as np
import pandas as pd
from analyze import R
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.unicode_minus':False,
                     'text.color':'#163248','axes.labelcolor':'#19334c','xtick.color':'#38556a',
                     'ytick.color':'#38556a','axes.spines.top':False,'axes.spines.right':False,
                     'axes.spines.left':False,'axes.edgecolor':'#aec1cc'})
colors={'base':'#7892a8','source':'#c06030','lead':'#078279','fixed':'#4759a0','fast':'#958156'}
names={'base':'无补偿','source':'长窗补偿','lead':'按年龄超前','fixed':'固定超前','fast':'短窗补偿'}
fig=plt.figure(figsize=(14.5,9.2))
gs=fig.add_gridspec(2,2,left=.087,right=.96,top=.795,bottom=.105,hspace=.7,wspace=.35)
fig.text(.047,.93,'横向力突然反向时，过时的补偿会侵蚀净空',size=22,weight='bold')
fig.text(.047,.877,'KF10 单门仿真    /    上排为 140 张随机切换地图，下排用另外 120 张地图检验规划裕量    /    各图均测试慢漂和突发时延',size=12,color='#47637a')
def start(a,title,subtitle,axis='x'):
    a.text(0,1.19,title,transform=a.transAxes,size=14,weight='bold')
    a.text(0,1.055,subtitle,transform=a.transAxes,size=10,color='#47637a')
    a.set_axisbelow(True)
    a.tick_params(length=0,pad=5)
    a.grid(axis=axis,color='#e3ebf0')
a=fig.add_subplot(gs[0,0])
start(a,'A    观测滞后与补偿响应','4401 号图、慢漂时延下的单次记录。虚线为外力真实值。','y')
d=pd.read_csv(R/'variable_trace.csv.gz')
d=d[(d.seed==4401)&(d.arm=='kf10')&(d.profile=='slow')&(d.event=='flip')]
u=d[d.method=='lead']
a.plot(u.ms,u.force,color='#243647',ls='--',lw=1.6,label='外力')
for m in ['source','fast','lead']:
    u=d[d.method==m]
    a.plot(u.ms,u.applied,color=colors[m],lw=1.7,label=names[m])
a.set_xlim(1150,2240)
a.set_ylim(-.39,.42)
a.set_xlabel('仿真时间（ms）与补偿量（N）')
a.legend(ncol=2,loc='lower left',fontsize=9,framealpha=.9)
a=fig.add_subplot(gs[0,1])
start(a,'B    每 280 项任务的触碰次数','同一行比较相同地图、噪声和时延，越少越好。')
t=pd.read_csv(R/'variable_summary.csv')
t=t[(t.arm=='kf10')&(t.delay=='both')].set_index(['event','method'])
for j,m in enumerate(['base','source','lead','fixed']):
    y=np.arange(3)+j*.205
    vals=[t.loc[e,m].touch for e in ['steady','flip','onset']]
    a.barh(y,vals,.175,color=colors[m],label=names[m])
    for x,v in zip(y,vals):a.text(v+2,x,str(int(v)),va='center',size=9)
a.set(yticks=np.arange(3)+.3,yticklabels=['持续','反向','突然出现'],ylim=(2.83,-.21),xlim=(0,168))
a.legend(loc='lower right',fontsize=9,frameon=False)
a=fig.add_subplot(gs[1,0])
start(a,'C    校准场景如何改变规划裕量','按图取最大净空损失，再用校准图的第 134 个顺序统计量。')
s=pd.read_csv(R/'margins.csv')
s=s[(s.arm=='kf10')&(s.event=='all')].set_index(['method','policy'])
keys=['base','source','fast','fixed','lead']
for j,m in enumerate(keys):
    x,z=[s.loc[m,k].margin_mm for k in ['steady','all']]
    a.plot([x,z],[j,j],color=colors[m],lw=2.5)
    a.scatter([x,z],[j,j],c=['white',colors[m]],edgecolors=colors[m],s=56,zorder=5)
    a.text(x-.9,j,f'{x:.1f}',ha='right',va='center',fontsize=10)
    a.text(z+.9,j,f'{z:.1f}',ha='left',va='center',fontsize=10)
a.set(yticks=np.arange(5),yticklabels=[names[k] for k in keys],ylim=(4.5,-.5),xlim=(15,51),xlabel='额外净空（mm）     空心为仅稳态，实心为全部事件')
a=fig.add_subplot(gs[1,1])
start(a,'D    放行的代价','每行 1,200 项新任务，按年龄超前补偿。拒绝仅为离线统计。')
z=s.loc['lead'].loc[['none','fixed20','steady','all']]
start_at=np.zeros(4)
for k,c,name in [('safe','#078279','安全通过'),('touch','#c06030','触碰'),('rejected','#d8e3eb','拒绝')]:
    v=z[k].to_numpy()
    a.barh(range(4),v,height=.55,left=start_at,color=c,label=name)
    for i,n in enumerate(v):
        if n>100:a.text(start_at[i]+n/2,i,str(n),ha='center',va='center',color='#19334c' if k=='rejected' else 'white',fontsize=10)
    start_at+=v
for i,n in enumerate(z.touch):a.text(1230,i,f'触碰 {int(n)}',color='#a74f28',va='center',fontsize=10)
a.set(yticks=range(4),yticklabels=['不拒绝','固定 20 mm','稳态校准','全部事件校准'],ylim=(3.51,-.5),xlim=(0,1490),xticks=[0,300,600,900,1200])
a.legend(loc='upper center',bbox_to_anchor=(.48,-.12),ncol=3,frameon=False,fontsize=10)
fig.savefig(R/'evidence.png',dpi=170)
