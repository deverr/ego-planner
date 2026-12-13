"""Paired effects, decision costs and lateral-disturbance stress test."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
from model import R

plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.unicode_minus':False,
                     'text.color':'#162f48','axes.labelcolor':'#19334c','xtick.color':'#38556a',
                     'ytick.color':'#38556a','axes.spines.top':False,'axes.spines.right':False,
                     'axes.spines.left':False,'axes.edgecolor':'#aec1cc'})
col=['#087e71','#4265aa']
names=['原始反馈','KF10']
fig=plt.figure(figsize=(13.7,8.7))
gs=fig.add_gridspec(2,2,left=.095,right=.96,top=.775,bottom=.13,hspace=.7,wspace=.42)
fig.text(.055,.93,'近期时延信息能否帮助无人机留出更多净空？',size=21,weight='bold')
fig.text(.055,.876,'EGO-Planner 单门仿真    /    独立测试 300 张图，另用 200 张图检验几何补救    /    不额外拒绝可用候选',size=12,color='#47637a')
def start(a,title,subtitle):
    a.text(0,1.19,title,transform=a.transAxes,size=14,weight='bold')
    a.text(0,1.055,subtitle,transform=a.transAxes,size=10,color='#47637a')
    a.set_axisbelow(True)
    a.tick_params(length=0,pad=6)
    a.grid(axis='x',color='#e3ebf0')
c=pd.concat([pd.read_csv(R/(p+'contrasts.csv')).assign(batch=i) for i,p in enumerate(['','rescue_'])])
c=c[(c.suite=='both')&(c.budget==0)].set_index(['batch','arm','baseline','metric'])
a=fig.add_subplot(gs[0,0])
start(a,'A    平均最小净空的变化','完整模型减对照。横线为按地图配对的 95% bootstrap 区间。')
for i,(batch,key) in enumerate([(0,'history'),(0,'recent'),(0,'no_brake'),(1,'history')]):
    for j,arm in enumerate(['raw','kf10']):
        t=c.loc[batch,arm,key,'clearance']
        y=i+j*.37
        a.plot([t.lo,t.hi],[y,y],lw=2.4,color=col[j])
        a.scatter(t.delta,y,s=52,color=col[j],edgecolor='white',zorder=4)
        a.text(t.hi+.08,y,f'{t.delta:+.2f}',va='center',color=col[j],fontsize=10)
a.axvline(0,color='#90a3b1',ls='--')
a.set(yticks=np.arange(4)+.185,yticklabels=['对历史均值','对近期时延','对禁用减速','对历史均值\n补救批次'],ylim=(3.8,-.4),
      xlim=(-.55,max(3.8,c.loc[1,'kf10','history','clearance'].hi+.85,c.loc[1,'raw','history','clearance'].hi+.85)),xlabel='净空增量（mm），正值为改善')
a=fig.add_subplot(gs[0,1])
start(a,'B    减速选择及时间代价','主批次完整模型，每种反馈有 346 项可执行任务。')
s=pd.read_csv(R/'summary.csv')
s=s[(s.budget==0)&(s.suite=='both')].set_index(['arm','rule'])
for j,arm in enumerate(['raw','kf10']):
    t=s.loc[arm,'full']
    a.barh(j,t.brake/t.fly*100,.41,color=col[j],label=names[j])
    a.text(t.brake/t.fly*100+1.4,j,f'{t.brake/t.fly:.1%}',va='center',color=col[j])
    a.text(0,j+.36,'相比禁用减速，平均晚 %.1f ms 过门'%c.loc[0,arm,'no_brake','cross_ms'].delta,va='center',size=10)
a.set(yticks=[0,1],yticklabels=names,ylim=(1.68,-.45),xlim=(0,100),xlabel='减速分支选择比例（%）')
for i,p in enumerate(['','rescue_']):
    a=fig.add_subplot(gs[1,i])
    start(a,['C    主批次触碰率','D    补救批次触碰率'][i],'分母为实际执行的任务。横向力为训练中未出现的压力条件。')
    t=pd.read_csv(R/(p+'summary.csv'))
    t=t[(t.budget==0)].set_index(['arm','suite','rule'])
    for j,arm in enumerate(['raw','kf10']):
        for k,(suite,key) in enumerate([('both','history'),('both','full'),('wind','history'),('wind','full')]):
            v=t.loc[arm,suite,key]
            y=k+.36*j
            x=v.touch_given_fly_pct
            a.barh(y,x,.3,color=col[j])
            a.text(x+1,y,f'{int(v.touch)}/{int(v.fly)}',va='center',fontsize=9)
    a.set(yticks=np.arange(4)+.18,yticklabels=['主条件 · 均值','主条件 · 完整','横向力 · 均值','横向力 · 完整'],ylim=(3.78,-.45),xlim=(0,70),xlabel='触碰率（%），右侧标出触碰次数 / 执行次数')
fig.legend(*fig.axes[1].get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.5,.007),ncol=2,frameon=False)
fig.savefig(R/'effects.png',dpi=165)
