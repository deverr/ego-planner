from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
from matplotlib import font_manager
if Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').exists():
    plt.rcParams['font.family']=['Noto Sans CJK JP','DejaVu Sans']
plt.rcParams.update({'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.spines.left':False,'axes.spines.bottom':False,'font.size':10,
                     'text.color':'#203653','axes.labelcolor':'#304969','xtick.color':'#425a70',
                     'ytick.color':'#425a70','legend.frameon':False})
out=Path(__file__).resolve().parent/'results'
e=pd.read_csv(out/'effects.csv')
r=pd.read_csv(out/'robust.csv')
d=e[(e.batch=='all')&(e.profile!='fifo50')]
raw=d[d.arm=='raw']
kf=d[d.arm=='kf10']
x=raw.mean_age_ms.to_numpy()
navy='#234c84'; teal='#00877f'; red='#c34e33'
fig,axes=plt.subplots(1,3,figsize=(13.6,5.1))
fig.subplots_adjust(left=.058,right=.981,bottom=.24,top=.695,wspace=.25)
fig.text(.036,.888,'时延增大时，跟踪误差和障碍净空损失的增幅差异很大',size=19,weight='bold')
fig.text(.036,.799,'400 条配对 B 样条轨迹   /   每条轨迹复用左右两个圆柱位置   /   固定请求时延组',size=11,color='#526c83')
for ax in axes:
    ax.set_axisbelow(True)
    ax.grid(axis='y',lw=.7,color='#dee6ec')
    ax.set_xlim(-6,110)
    ax.set_xticks([0,22.5,52.5,72.5,102.5],['0','22.5','52.5','72.5','102.5'])
    ax.set_xlabel('控制器实际平均观测年龄 (ms)',labelpad=7)
    ax.tick_params(length=0,pad=6)
for ax,title in zip(axes,['无补偿时的平均误差 (cm)','两侧较大的净空损失均值 (cm)','预留 10 cm 仍触及包络的轨迹 (%)']):
    ax.set_title(title,loc='left',pad=10,weight='bold',size=12)
def line(ax,values,color,name):
    ax.plot(x,values,'o-',color=color,label=name,lw=2,ms=5)
line(axes[0],raw.rmse_cm,navy,'跟踪 RMSE')
line(axes[0],raw.mean_worst_cm,red,'净空损失')
for ax,col in zip(axes[1:],['mean_worst_cm','guard10_fail_pct']):
    line(ax,raw[col],red,'无补偿')
    line(ax,kf[col],teal,'KF10')
axes[0].set_ylim(0,37)
axes[1].set_ylim(0,8.7)
axes[2].set_ylim(0,31)
for ax in axes:
    ax.legend(loc='upper left',ncol=2,fontsize=9,handlelength=1.6,columnspacing=1.)
    for ln in ax.lines:
        y=ln.get_ydata()[-1]
        ax.text(x[-1]-2,y+.025*ax.get_ylim()[1],f'{y:.2f}',ha='right',color=ln.get_color(),size=10,weight='bold')
fig.text(.036,.048,'净空损失 = 参考轨迹最小轴距 − 实际轨迹最小轴距。任一侧触及假定包络即记为一次，该比例仅对应本次模拟场景。',size=10,color='#4c687e')
fig.savefig(out/'effect.png',dpi=160)
plt.close(fig)

sel=['constant','geometry','directed','envelope_geo','envelope']
labels=['固定裕量','参考运动学','运动学 + 时延','双模型运动学','双模型 + 时延']
fig,axes=plt.subplots(1,2,figsize=(11.2,5.7))
fig.subplots_adjust(left=.18,right=.965,top=.72,bottom=.22,wspace=.16)
fig.text(.038,.89,'不同裕量规则在新轨迹上的表现',size=19,weight='bold')
fig.text(.038,.815,'100 个独立测试种子   /   每个种子同时检查 48 个条件   /   校准目标为 95% 联合覆盖',size=11,color='#526c83')
for j,(ax,col,title,maximum) in enumerate(zip(axes,['mean_cm','joint_cov_pct'],['平均额外裕量 (cm)','测试集联合覆盖率 (%)'],[21,112])):
    for arm,color,offset,name in [('raw',navy,.17,'无补偿'),('kf10',teal,-.17,'KF10')]:
        y=np.arange(5)[::-1]+offset
        b=r[r.arm==arm].set_index('rule').loc[sel,col]
        ax.barh(y,b,height=.27,color=color,label=name)
        for yy,v in zip(y,b):
            ax.text(v+.012*maximum,yy,f'{v:.2f}' if not j else f'{v:.0f}%',va='center',color=color,size=9)
    ax.set_yticks(np.arange(5)[::-1],labels if j==0 else ['']*5)
    ax.set_xlim(0,maximum)
    ax.set_axisbelow(True);ax.grid(axis='x',color='#dee6ec')
    ax.set_title(title,loc='left',pad=10,weight='bold',size=12)
    ax.tick_params(length=0,pad=6)
    if j: ax.axvline(95,ls='--',color=red,lw=1.1,alpha=.8)
axes[0].legend(ncol=2,loc='upper left',bbox_to_anchor=(-.42,-.12))
fig.text(.038,.04,'覆盖率按整组计算。所有条件都满足预测裕量不小于实测净空损失，该组才算覆盖。测试结果没有提供单次通行保证。',color='#4c687e',size=10)
fig.savefig(out/'policies.png',dpi=160)
