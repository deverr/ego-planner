import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
import numpy as np
import pandas as pd
from pathlib import Path
R=Path('results')
C=R/'confirm'
navy='#153449'
teal='#00796F'
gray='#52677B'
ochre='#BE5822'
blue='#3A6EB3'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
    'font.size':11,'axes.labelcolor':navy,'text.color':navy,'xtick.color':gray,'ytick.color':gray})
fig,axes=plt.subplots(2,2,figsize=(14,9.3))
fig.subplots_adjust(left=.135,right=.95,bottom=.128,top=.818,wspace=.32,hspace=.58)
fig.text(.045,.93,'连续穿过三道错位门，时延怎样改变安全余量？',fontsize=23,weight='bold')
fig.text(.046,.88,'闭环数值仿真     /     主试验 360 图     /     同图时延干预 240 图     /     另采时序独立复核 486 图',color=gray,fontsize=13)
a,b,c,d=axes.flat
for ax in axes.flat:
    for spine in ax.spines.values():spine.set_visible(False)
    ax.tick_params(length=0,pad=6)
    ax.set_axisbelow(True)
    ax.grid(axis='x' if ax in [a,d] else 'y',color='#E1E9EF')
def title(ax,s):ax.set_title(s,loc='left',weight='bold',fontsize=14,pad=14)
title(a,'A   八种方法的安全完成率')
title(b,'B   同一条路线，三处局部修正窗口')
title(c,'C   独立复核，额外反馈时延与实际最小净空')
title(d,'D   平滑样条加双次修正，相对 MINCO 的完成率差')
s=pd.read_csv(R/'summary.csv').query("by=='all'").set_index(['split','rule'])
names=['EGO 反弹','GCOPTER','GCOPTER 居中','最大净空','提升树','MINCO','一次修正','双次修正']
methods=['ego','gcopter','gc_center','fixed','tree','minco','once','twice']
for name,label,off,color in [('main','标称',-.16,teal),('shift','慢电机',.16,ochre)]:
    a.barh(np.arange(8)+off,[s.loc[(name,k),'success_pct'] for k in methods],height=.29,color=color,label=label)
a.set_yticks(range(8),names)
a.set_xlim(0,100)
a.xaxis.set_major_formatter(PercentFormatter(100))
a.invert_yaxis()
a.legend(loc='lower center',bbox_to_anchor=(.5,-.32),ncol=2,frameon=False)
t=pd.read_csv(R/'trace.csv.gz').query("seed==8101 and rule=='twice'")
g=pd.read_csv(R/'gates.csv.gz').query('seed==8101')
for gate in g.itertuples():
    x=(2+4*gate.stage)*gate.speed
    b.axvspan(x-.55*gate.speed,x-.3*gate.speed,color='#FBE7C9')
    sign=np.sign(gate.y0-gate.y1)
    low,hi=sorted([gate.y0-sign*(gate.r0+.33),gate.y1+sign*(gate.r1+.33)])
    b.plot([x,x],[-.55,low],color='#ABBBC8',lw=4)
    b.plot([x,x],[hi,.55],color='#ABBBC8',lw=4)
b.plot(t.rx,t.ry,color=blue,lw=1.7,ls='--',label='参考')
b.plot(t.x,t.y,color=teal,lw=1.7,label='实际')
b.set(xlim=(0,t.x.max()),ylim=(-.55,.55),ylabel='横向位置（m）',xlabel='前进距离（m）')
b.legend(loc='upper center',frameon=False,ncol=2)
m=pd.read_csv(C/'matched_summary.csv').query("split=='all'")
for key,label,color,marker in [('minco','MINCO',gray,'o'),('twice','原双次修正',blue,'^'),('smooth_twice','平滑样条加双次修正',teal,'s')]:
    z=m[m.rule==key].sort_values('extra')
    c.plot(z.extra,z.gap_mm,label=label,color=color,lw=2,marker=marker,ms=7)
c.set_xticks([0,50,100])
c.set(xlim=(-5,105),xlabel='额外反馈时延（ms）',ylabel='全程最小净空的均值（mm）')
c.legend(loc='lower left',frameon=False,fontsize=10)
fx=pd.read_csv(C/'matched_effects.csv').query("rule=='smooth_twice' and test=='vs_minco'")
pairs=[('all','mean'),('main','mean'),('shift','mean'),('all','0'),('all','50'),('all','100')]
for i,(group,extra) in enumerate(pairs):
    r=fx[(fx.split==group)&(fx.extra==extra)].iloc[0]
    color=teal if i==0 else blue if i<3 else gray
    d.plot([r.success_pp_lo,r.success_pp_hi],[i,i],color=color,lw=2)
    d.scatter([r.success_pp],[i],s=60,color=color,zorder=4)
d.axvline(0,color=ochre,ls=':',lw=1.4)
d.set_yticks(range(6),['全图等权','标称','慢电机','0 ms','50 ms','100 ms'])
d.set_ylim(5.5,-.55)
d.set_xlabel('百分点及地图配对 95% 区间')
fig.text(.045,.03,'B 图取主试验首张地图，灰线为扣除机体半径后的门界，底色标出两次决策之间的区段。C、D 图使用另一批地图与 ROS 时序。',color=gray,fontsize=10)
fig.savefig(R/'overview.png',dpi=165,facecolor='white')
