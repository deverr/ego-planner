from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np

root=Path(__file__).resolve().parent/'results'
df=pd.read_csv(root/'summary.csv')
if Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').exists():
    plt.rcParams['font.family']=['Noto Sans CJK JP','DejaVu Sans']
plt.rcParams.update({'font.size':10,'axes.unicode_minus':False,'text.color':'#19344b',
                     'xtick.color':'#466078','ytick.color':'#203e56'})
fig,axes=plt.subplots(1,2,figsize=(12.4,6.8))
fig.subplots_adjust(left=.19,top=.77,right=.96,bottom=.16,wspace=.13)
fig.text(.032,.905,'双柱通道中的 EGO 轨迹筛选',size=20,weight='bold')
fig.text(.032,.846,'60 张新地图 × 3 档时延，每个方法、每种控制配置各 180 次任务。横条表示无触及完成率。',size=11)
rules=['ego','zero','cm_1','cm_2','cm_3','cm_5','cm_8','constant','speed_age','envelope_geo','envelope']
labels=['EGO 原输出','仅包络','固定 1 cm','固定 2 cm','固定 3 cm','固定 5 cm','固定 8 cm','校准固定值','速度 × 时延 + 校准','双模型，无时延特征','双模型，含时延特征']
for j,(ax,arm,title) in enumerate(zip(axes,['raw','kf10'],['无预测补偿','KF10 补偿'])):
    y=np.arange(len(rules))[::-1]
    d=df[(df.arm==arm)&(df.profile=='all')].set_index('rule').loc[rules]
    colors=['#466780']*9+['#bd702f','#007f75']
    ax.barh(y,d.safe_pct,color=colors,height=.62)
    for i,(_,v) in enumerate(d.iterrows()):
        ax.text(v.safe_pct+1.4,y[i],f'{v.safe_pct:.1f}%',va='center',ha='left',fontsize=9,color=colors[i])
    ax.set_title(title,loc='left',size=13,weight='bold',pad=8)
    ax.set_yticks(y,labels if j==0 else ['']*len(y))
    ax.set_xticks([0,25,50,75,100])
    ax.set_xlim(0,115); ax.set_ylim(-.6,10.6)
    ax.set_axisbelow(True); ax.grid(axis='x',color='#e3eaef')
    ax.tick_params(length=0,pad=7)
    ax.spines[:].set_visible(False)
fig.text(.032,.041,'每张地图有三道门。找不到轨迹、终点误差超过 0.5 m、机体包络触及圆柱均记为失败。',size=10,color='#48637d')
fig.savefig(root/'completion.png',dpi=160)

# Each failed task is counted once. A contact before an abort takes priority.
e=pd.read_csv(root/'narrow/episodes.csv')
e['outcome']=np.select([e.gap<=0,e.status=='ego_failed',e.status=='no_candidate',e.status=='complete'],
                       ['hit','solver','empty','clear'],default='other')
assert not (e.outcome=='other').any()
names=['ego','zero','cm_2','envelope_geo','mismatch','envelope']
labels=['EGO 原输出','仅包络','固定 2 cm','无时延特征','错配时延','正确时延']
fig,axes=plt.subplots(1,2,figsize=(12.6,5.5))
fig.subplots_adjust(left=.15,right=.94,top=.74,bottom=.28,wspace=.18)
fig.text(.04,.893,'窄门对照：完成、触及与规划失败',size=19,weight='bold')
fig.text(.04,.811,'60 张新地图，每组 180 个任务。数字为各类任务数，右侧为无触及完成率。',size=11)
for j,(ax,arm,title) in enumerate(zip(axes,['raw','kf10'],['无预测补偿','KF10 补偿'])):
    y=np.arange(len(names))[::-1]
    d=pd.crosstab(e[e.arm==arm].rule,e[e.arm==arm].outcome).loc[names]
    left=np.zeros(len(names))
    for cat,color,label in zip(['clear','hit','empty','solver'],['#007f75','#c14730','#eab45a','#75899e'],
                               ['无触及完成','触及包络','无可行候选','EGO 求解失败']):
        counts=d[cat].to_numpy()
        ax.barh(y,counts,left=left,height=.66,color=color,label=label)
        for x,yy,val in zip(left,y,counts):
            if val>=8:ax.text(x+val*.5,yy,str(val),ha='center',va='center',fontsize=8,color='#19344b' if cat=='empty' else 'white')
        left+=counts
    for yy,c in zip(y,d.clear):
        ax.text(184,yy,f'{c/1.8:.1f}%',ha='left',va='center',size=9)
    ax.set_yticks(y,labels if j==0 else ['']*len(names))
    ax.set_xticks([0,60,120,180]);ax.set_xlim(0,205)
    ax.set_title(title,loc='left',pad=9,weight='bold',size=13)
    ax.tick_params(length=0,pad=7);ax.spines[:].set_visible(False)
axes[0].legend(ncol=4,frameon=False,loc='upper left',bbox_to_anchor=(-.28,-.16))
fig.text(.04,.04,'柱间扣除机体直径后剩余 6–22 cm。每个任务归入一类，提前中止前如有触及，优先记为触及。少于 8 次的色块省略数字。',color='#526b7d',size=10)
fig.savefig(root/'narrow/outcomes.png',dpi=160)
