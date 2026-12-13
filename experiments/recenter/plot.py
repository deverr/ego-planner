import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pathlib import Path
R=Path('results')
navy='#173753'; teal='#007A71'; orange='#BB5526'; gray='#536D83'; blue='#3B78A3'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'font.size':11,'axes.labelcolor':navy,'text.color':navy,
                     'xtick.color':gray,'ytick.color':gray})
fig,axes=plt.subplots(2,2,figsize=(14,9))
fig.subplots_adjust(left=.11,right=.96,bottom=.13,top=.816,wspace=.30,hspace=.57)
fig.text(.046,.926,'两次修正 B 样条，平衡穿门时的两侧净空',weight='bold',fontsize=23)
fig.text(.047,.879,'主测试和独立验证各 240 张地图   /   每图 6 种扰动   /   使用同一二次外推控制器   /   所有拒飞均计入未完成',fontsize=12,color=gray)
s=pd.read_csv(R/'summary.csv').query("by=='all' and split=='main'").set_index('rule')
z=pd.read_csv(R/'admission.csv').query("level=='q90'").set_index('rule')
a,b,c,d=axes.flat
for ax in axes.flat:
    for k in ax.spines:ax.spines[k].set_visible(False)
    ax.tick_params(length=0,pad=6)
    ax.set_axisbelow(True)
def title(ax,t):ax.set_title(t,loc='left',fontsize=14,weight='bold',pad=13)
title(a,'A   主测试，全部执行时的触碰次数')
title(b,'B   两次更新分别带来多少净空改善')
title(c,'C   独立验证，起飞前筛选后的任务结果')
title(d,'D   相同放行规则下的安全与完成率')
names=['固定净空','提升树','提升树（不减速）','居中','一次修正','两次修正']
keys=['fixed','tree','fasttree','center','once','twice']
colors=['#9CABBA',blue,'#779CB6','#90A4B5','#56A79C',teal]
def bars(ax,values):
    ax.barh(range(len(values)),values,color=colors,height=.62)
    ax.set_yticks(range(len(keys)),names)
    ax.invert_yaxis()
    ax.grid(axis='x',color='#e3eaee')
bars(a,s.loc[keys,'hits'])
a.set_xlim(0,s.hits.max()*1.2)
for j,v in enumerate(s.loc[keys,'hits']):a.text(v+1.7,j,f'{v}',va='center',weight='bold')
a.set_xlabel('触碰次数（每种方法 1,440 次）')
v=pd.read_csv(R/'contrasts.csv')
for i,(key,base,desc) in enumerate([('once','center','一次修正 − 居中'),('twice','once','两次修正 − 一次修正'),('twice','tree','两次修正 − 提升树')]):
    for j,(split,col) in enumerate([('main',teal),('shift',orange)]):
        r=v[(v.rule==key)&(v.base==base)&(v.split==split)].iloc[0]
        y=i*1.15+j*.24
        b.plot([r.gap_lo,r.gap_hi],[y,y],lw=2.7,color=col)
        b.scatter(r.gap,y,c=col,s=48,zorder=4,label=('主测试' if j==0 else '外推') if i==0 else None)
    b.text(-.4,i*1.15-.23,desc,fontsize=10,bbox=dict(facecolor='white',edgecolor='none',pad=1.0))
b.legend(loc='upper right',ncol=2,frameon=False,fontsize=10)
b.set_ylim(2.95,-.83)
b.set_xlim(-.55,max(5.3,v.gap_hi.max()+.3))
b.set_yticks([]);b.axvline(0,c=gray,lw=1)
b.grid(axis='x',color='#e3eaee')
b.set_xlabel('平均最小净空的配对变化及 95% 区间（mm）')
for col,color,label in [('done',teal,'按时安全完成'),('contact',orange,'触碰'),('reject','#dbe4eb','拒飞')]:
    vals=z.loc[keys]
    x=100-vals.launch if col=='reject' else vals[col]
    pos={'done':0,'contact':vals.done,'reject':vals.launch}[col]
    c.barh(range(len(keys)),x,left=pos,color=color,height=.62,label=label)
c.set_yticks(range(len(keys)),names)
c.set_ylim(5.6,-1.5);c.set_xlim(0,100)
c.legend(loc='upper center',ncol=3,frameon=False,fontsize=10)
c.set_xlabel('占全部任务比例（%），校准目标 90%')
for i,w in enumerate(z.loc[keys,'done']):
    c.text(w-1,i,f'{w:.1f}%',color='white',ha='right',va='center',fontsize=10)
v=pd.read_csv(R/'admission.csv')
for key,color,label in [('tree',blue,'提升树'),('twice',teal,'两次修正')]:
    sub=v[v.rule==key].set_index('level').loc[['q95','q90','q80','open']]
    d.plot(sub.done,sub.contact,'o-',color=color,label=label,markersize=6,lw=2)
    d.scatter(sub.loc['q90','done'],sub.loc['q90','contact'],s=125,facecolor='none',edgecolor=color,zorder=3)
d.set_ylim(bottom=-.15)
d.grid(color='#e3eaee')
d.set_xlabel('按时安全完成率（%）')
d.set_ylabel('全任务触碰率（%）')
d.legend(loc='upper left',frameon=False)
fig.text(.047,.038,'D 依次连接 95%、90%、80% 校准门槛与全放行。空心圈标记 90% 设置。校准目标按地图定义，不能当成已放行任务的安全保证。',fontsize=10,color=gray)
fig.savefig(R/'overview.png',dpi=175)
