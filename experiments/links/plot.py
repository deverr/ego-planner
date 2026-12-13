"""Build a compact overview with common denominators and explicit reserve."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np
import pandas as pd
from pathlib import Path
R=Path('results')
navy='#173950'
teal='#007d75'
orange='#c55828'
blue='#417ba7'
gray='#60798a'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'font.size':11,'axes.labelcolor':navy,'text.color':navy,
                     'xtick.color':navy,'ytick.color':navy})
s=pd.read_csv(R/'summary.csv')
h=pd.read_csv(R/'horizon_summary.csv')
fig,axes=plt.subplots(2,2,figsize=(14,9))
fig.subplots_adjust(left=.083,right=.955,bottom=.135,top=.811,wspace=.29,hspace=.62)
fig.text(.048,.927,'两路里程计时延如何影响穿门安全？',fontsize=23,weight='bold')
fig.text(.048,.878,'180 张独立测试图   /   每格 1,080 项任务   /   固定在 1.45 s 选路，1.50 s 后分叉   /   图中时延均为基础队列外的附加值',fontsize=12,color=gray)
for ax in axes.flat:
    for k in ax.spines: ax.spines[k].set_visible(False)
    ax.tick_params(length=0,pad=6)
    ax.set_axisbelow(True)
a,b,c,d=axes.flat
def title(ax,text):
    ax.set_title(text,loc='left',fontsize=14,weight='bold',pad=14)
def heat(ax,col,colors,suffix):
    z=s[s.rule=='both'].pivot(index='C',columns='P',values=col)
    ax.imshow(z,cmap=LinearSegmentedColormap.from_list('risk',colors),aspect='auto')
    for (i,j),v in np.ndenumerate(z.to_numpy()):
        shade=(v-z.min().min())/(z.max().max()-z.min().min())
        ax.text(j,i,f'{v:.1f}'+suffix,ha='center',va='center',weight='bold',fontsize=12,
                color='white' if shade>.6 else navy)
    ax.set_xticks(range(len(z.columns)),z.columns)
    ax.set_yticks(range(len(z)),z.index)
    ax.set_xticks(np.arange(.5,4.5),minor=True)
    ax.set_yticks([.5,1.5],minor=True)
    ax.tick_params(which='minor',length=0)
    ax.grid(which='minor',color='white',lw=3)
    ax.set_xlabel('规划端附加时延（ms）')
    ax.set_ylabel('控制端附加时延（ms）')
title(a,'A   选路后的触碰率')
heat(a,'hit_pp',['#f8f2eb','#f7b784','#9f340d'],'%')
title(b,'B   选路后的平均最小净空（mm）')
heat(b,'actual',['#f1f7f7','#74c5bc','#00675f'],'')
title(c,'C   固定路线，改变超出预测时限后的处理')
title(d,'D   固定路线的水平跟踪误差')
for ax,col,label in [(c,'hit_pp','触碰率（%）'),(d,'rmse','平均 RMSE（mm）')]:
    ax.grid(axis='y',color='#d7e3e8')
    for i,(k,name,color) in enumerate([('original','返回旧测量',orange),('clip','冻结预测',gray),
                         ('coast','匀速续推',teal),('quadratic','二次外推',blue)]):
        y=h[h.variant==k].sort_values('C')
        ax.bar(np.arange(3)+.2*(i-1.5),y[col],width=.182,label=name,color=color)
    ax.set_xticks(range(3),['0','50','100'])
    ax.set_xlabel('控制端附加时延（ms）')
    ax.set_ylabel(label)
    ax.set_ylim(0,h[col].max()*1.28)
    ax.legend(frameon=False,ncol=4,fontsize=9.5,loc='upper center',columnspacing=1,handlelength=1)
fig.text(.048,.034,'上排使用双路消息年龄与规划端观测，沿用原始 KF10。下排固定为最大参考净空路线，120 ms 内算法完全相同。数据来自单门仿真。',fontsize=10,color=gray)
fig.savefig(R/'overview.png',dpi=175)
plt.close(fig)
fig,(a,b)=plt.subplots(1,2,figsize=(13.5,5.8))
fig.subplots_adjust(left=.083,right=.955,bottom=.235,top=.705,wspace=.29)
fig.text(.045,.911,'缓慢增加反馈时延后，预测方式仍会改变安全距离损失',fontsize=21,weight='bold')
fig.text(.046,.838,'新图确认   /   120 张地图，每档 720 次穿门   /   相同参考路线与噪声   /   控制端附加时延在 0.6–1.1 s 内逐步生效',fontsize=11.5,color=gray)
x=pd.read_csv(R/'ramp_summary.csv').drop_duplicates(['C','variant'])
y=pd.read_csv(R/'loss_tail.csv').query("sample=='ramp'")
for ax in [a,b]:
    for k in ax.spines:ax.spines[k].set_visible(False)
    ax.set_axisbelow(True)
    ax.grid(axis='y',color='#d7e3e8')
    ax.set_xticks([0,50,100])
    ax.set_xlim(-10,119)
    ax.tick_params(length=0,pad=6)
    ax.set_xlabel('控制端附加时延（ms）')
title(a,'A   每档任务的触碰率')
title(b,'B   每图最坏净空损失的第 90 百分位')
for i,(v,name,col) in enumerate([('original','原始回退',orange),('coast','匀速续推',blue),('quadratic','二次外推',teal)]):
    z=x[x.variant==v].sort_values('C')
    a.plot(z.C,z.hit_pp,'o-',color=col,label=name,lw=2.4)
    a.text(104,z.hit_pp.iloc[-1],f'{z.hit_pp.iloc[-1]:.1f}%',color=col,va='center',fontsize=11,weight='bold')
    u=y[y.rule==v].sort_values('C')
    b.errorbar(u.C+4*(i-1),u.p90,yerr=[u.p90-u.lo,u.hi-u.p90],fmt='o',color=col,capsize=4,lw=2)
    b.text(109,u.p90.iloc[-1],f'{u.p90.iloc[-1]:.1f}',color=col,va='center',fontsize=11,weight='bold')
a.set_ylim(0,53)
a.set_ylabel('触碰率（%）')
a.legend(ncol=3,loc='upper left',frameon=False,fontsize=10,columnspacing=1)
b.set_ylim(0,94)
b.set_ylabel('净空损失（mm）')
fig.text(.045,.048,'B 对每张地图的六种扰动取最大损失，再按地图统计。误差棒为分层重采样的 95% 区间，点位左右错开方便阅读。图中数值仅适用于本次仿真。',fontsize=10,color=gray)
fig.savefig(R/'confirmation.png',dpi=175)
