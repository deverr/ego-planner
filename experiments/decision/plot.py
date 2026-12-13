"""Rebuild the paper overview from the result tables."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pathlib import Path
R=Path('results')
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'font.size':11,'axes.titleweight':'bold','axes.labelcolor':'#36516A',
                     'text.color':'#132D42','xtick.color':'#425D72','ytick.color':'#425D72'})
navy='#153651'
teal='#007F77'
orange='#CE622E'
blue='#3976A4'
pale='#B9CDD9'
fig,axes=plt.subplots(2,2,figsize=(14,9))
fig.subplots_adjust(left=.081,right=.956,bottom=.125,top=.817,hspace=.57,wspace=.36)
fig.text(.047,.930,'观测更新能为四旋翼穿门保留多少安全距离？',fontsize=23,weight='bold')
fig.text(.048,.886,'独立三情形测试    /    160 张新地图    ·    2 种时延    ·    每图 6 种扰动    ·    1,920 项任务    /    所有路线在 1.50 s 后分叉',fontsize=12,color='#36516A')
for ax in axes.flat:
    for k in ax.spines:ax.spines[k].set_visible(False)
    ax.tick_params(length=0,pad=6)
    ax.set_axisbelow(True)
    ax.grid(axis='y',color='#DBE6EB',lw=.8)
def label(a,t):
    a.set_title(t,loc='left',fontsize=14,pad=14)
a,b,c,d=axes.flat
label(a,'A   保留 50 ms 选路时间，触碰仍有下降')
s=pd.read_csv(R/'summary.csv').query("split=='third' and event=='all'").set_index('rule')
k=['t1250','t1450','tree1250','tree1450','oracle']
x=[0,1,2.4,3.4,4.8]
bars=a.bar(x,s.loc[k,'touch_pct'],width=.76,color=[pale,teal,pale,teal,navy])
a.set_xticks(x,['回归 1.25','回归 1.45','树 1.25','树 1.45','全知'])
a.set_ylim(0,5.4)
a.set_ylabel('触碰率（%）')
for rect,name in zip(bars,k):
    a.text(rect.get_x()+.38,rect.get_height()+.11,str(s.at[name,'hits'])+' 次',ha='center',fontsize=11,weight='bold')
label(b,'B   最坏净空的损失来自两类信息缺口')
z=pd.read_csv(R/'decomposition.csv').query("split=='third'")
t=z.cut.to_numpy()/1000
b.bar(t,z.future_mm,width=.036,color=blue,label='切换尚未发生或刚发生')
b.bar(t,z.pending_mm,width=.036,bottom=z.future_mm,color=orange,label='切换后观测尚未送达')
b.set_xticks(t,[f'{v:.2f}' for v in t])
b.set_xlabel('观测截止时刻（s）')
b.set_ylabel('平均损失下界（mm）')
b.set_ylim(0,3.65)
b.legend(loc='upper right',frameon=False,fontsize=10)
for j,v in zip(t,z.total_mm):
    b.text(j,v+.08,f'{v:.2f}',ha='center',fontsize=10)
label(c,'C   所需裕量改变了路线冲突的频率')
f=pd.read_csv(R/'frontier.csv').query("split=='third'").groupby(['cut','reserve_mm']).sum(numeric_only=True)
for cut,col in [(1250,navy),(1450,teal),(1500,orange)]:
    v=f.loc[cut]
    c.plot(v.index,100*v.hidden_conflict/v.n,label=f'{cut/1000:.2f} s',lw=2.4,color=col)
c.legend(loc='upper left',ncol=3,frameon=False,fontsize=10)
c.set_ylabel('额外冲突组占比（%）')
c.set_xlabel('要求超过的净空（mm）')
c.set_ylim(0,1.32*(100*f.hidden_conflict/f.n).max())
c.set_xlim(0,40)
label(d,'D   新观测与时间特征的贡献可以分开检验')
v=pd.read_csv(R/'contrasts.csv').query("split=='third' and event=='all'")
for i,(m,ref,desc) in enumerate([('tree1450','tree1250','树模型，更新观测'),('tree1450','tree_no_clock','树模型，加入时间特征'),('t1450','t1250','岭回归，更新观测'),('robust','t1450','岭回归，换最坏标签')]):
    r=v[(v.rule==m)&(v.baseline==ref)].iloc[0]
    color=teal if r.touch_pp_hi<0 else orange
    d.plot([r.touch_pp_lo,r.touch_pp_hi],[i,i],lw=2.4,color=color)
    d.scatter([r.touch_pp],[i],s=52,color=color,zorder=3)
    d.text(-2.32,i-.18,desc,fontsize=10)
    d.text(.94,i+.07,f'{r.touch_pp:+.2f}',ha='right',fontsize=10,color=color,weight='bold')
d.set_yticks([])
d.grid(axis='x',color='#DBE6EB',lw=.8)
d.axvline(0,c=navy,lw=1)
d.set_ylim(3.4,-.65)
d.set_xlim(-2.37,1.03)
d.set_xlabel('触碰率变化（百分点）及 95% 配对区间')
fig.text(.048,.032,'B、C 按 640 组匹配情形计算，基于原始有限候选集。D 按地图重采样 10,000 次。所有结果来自仿真，1.50 s 截止未留计算时间。',fontsize=10,color='#425D72')
fig.savefig(R/'overview.png',dpi=175,facecolor='white')
