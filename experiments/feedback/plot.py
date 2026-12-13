"""Render the main evidence, in millimetres and mission counts."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from analyze import R
from matplotlib.font_manager import FontProperties

plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.unicode_minus':False,
                     'text.color':'#19334c','axes.labelcolor':'#19334c','xtick.color':'#38556a',
                     'ytick.color':'#38556a','axes.spines.top':False,'axes.spines.right':False,
                     'axes.spines.left':False,'axes.edgecolor':'#aec1cc'})
teal,blue,red,grey='#118275','#375f9b','#c44832','#8094a2'
fig=plt.figure(figsize=(13.6,8.2))
gr=fig.add_gridspec(2,2,left=.085,right=.97,top=.775,bottom=.115,hspace=.69,wspace=.37)
fig.text(.04,.93,'时延改变净空的方向，取决于控制器和轨迹',size=21,weight='bold')
fig.text(.04,.875,'EGO-Planner 单门仿真    /    参考轨迹和噪声配对    /    研究用机体半径 0.33 m    /    数值均来自独立测试地图',size=12,color='#47637a')
def setup(ax,title,subtitle):
    ax.text(0,1.17,title,transform=ax.transAxes,size=14,weight='bold')
    ax.text(0,1.045,subtitle,transform=ax.transAxes,size=10,color='#47637a')
    ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=6)
    ax.grid(axis='x',color='#e3ebf0')
a=fig.add_subplot(gr[0,0])
setup(a,'A    时延额外吃掉多少净空','相对零时延的变化，正值代表更靠近障碍。点为平均值，线为第 5–95 百分位。')
p=pd.read_csv(R/'paired.csv')
for y,(arm,profile) in enumerate([('raw','slow'),('raw','burst'),('kf10','slow'),('kf10','burst')]):
    v=p[(p.arm==arm)&(p.profile==profile)].actual_delta_mm
    c=teal if y<2 else blue
    a.plot(v.quantile([.05,.95]),[y,y],lw=3,color=c)
    a.scatter(v.mean(),y,s=72,color=c,edgecolor='white',zorder=4)
    a.text(v.mean(),y-.18,f'{v.mean():+.1f}',ha='center',color=c,weight='bold')
a.axvline(0,color='#94a9b8',ls='--')
a.set(yticks=range(4),yticklabels=['原始 · 慢漂','原始 · 突发','KF10 · 慢漂','KF10 · 突发'],ylim=(3.43,-.64),xlim=(-52,13),xlabel='净空损失增量（mm），每组 142 张图')
a=fig.add_subplot(gr[0,1])
setup(a,'B    决策时能预测多准','预测两柱的有符号净空损失，按地图等权。数值越小越好。')
s=pd.read_csv(R/'summary.csv')
s=s[s.suite=='both'].set_index(['arm','rule'])
for j,(arm,c) in enumerate([('raw',teal),('kf10',blue)]):
    x=np.array([s.loc[(arm,r),'mae_mm'] for r in ('geometry','history','recent','full')])
    y=np.arange(4)+.35*j
    a.barh(y,x,.31,color=c,label=['原始','KF10'][j])
    for xi,yi in zip(x,y):a.text(xi+.1,yi,f'{xi:.2f}',va='center',size=9)
a.set(yticks=np.arange(4)+.17,yticklabels=['仅几何','加历史均值','加近期时延','再加跟踪偏差'],ylim=(3.83,-.4),xlim=(0,12),xlabel='平均绝对误差（mm）')
a.legend(loc='lower right',frameon=False,fontsize=9)
for idx,arm in enumerate(['raw','kf10']):
    a=fig.add_subplot(gr[1,idx])
    setup(a,['C    原始反馈','D    KF10 补偿'][idx]+'   /   新窄门上的决策结果','每行 200 张图 × 两种时延，含 54 项没有初始候选。数字为次数。')
    d=pd.read_csv(R/'confirm_summary.csv')
    d=d[(d.suite=='both')&(d.arm==arm)].set_index('rule').loc[['rank_full','direction','screen','screen_history','legacy']]
    ypos=np.arange(5)
    start=np.zeros(5)
    for col,c,name,tc in [('safe',teal,'安全穿门','white'),('touch',red,'触碰','white'),('bypass','#abc2d8','绕行','#19334c'),('reject','#dfebf1','拒绝','#19334c'),('missing','#8799aa','无候选','white')]:
        val=d[col].to_numpy()
        a.barh(ypos,val,.67,left=start,color=c,label=name)
        for x,y,v in zip(start,ypos,val):
            if v>19:a.text(x+v/2,y,str(v),va='center',ha='center',color=tc,fontsize=10)
        start+=val
    for y,v in enumerate(d.touch):a.text(411,y,f'触碰 {v}',color=red if v else grey,va='center',size=9)
    a.set(yticks=ypos,yticklabels=['仅排序','加方向检查','再加零阈值','换用历史均值','旧包络规则'],ylim=(4.5,-.5),xticks=[0,100,200,300,400],xlim=(0,468))
fig.legend(*a.get_legend_handles_labels(),ncol=5,frameon=False,loc='lower center',bbox_to_anchor=(.5,.002))
fig.savefig(R/'evidence.png',dpi=170)
