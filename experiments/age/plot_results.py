"""Optional. python3 plot_results.py [results directory] with matplotlib and pandas."""
import sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
root=Path(sys.argv[1]) if len(sys.argv)>1 else Path("results")
a=pd.read_csv(root/"timing_check.csv")
a=a[(a.metric=="track_rmse_m") & (a.method=="kf10+lp") & (a.baseline=="kf10+mean")].set_index("profile")
a=a.loc[["fixed20","fixed50","fifo20","fifo50","switch"]]
fig,axes=plt.subplots(1,2,figsize=(10,4.6),gridspec_kw={"wspace":.48})
ink="#152f42"
teal="#007971"
for ax in axes:
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0,labelcolor=ink,labelsize=9,pad=6)
    ax.grid(axis="x",color="#e2e9ec")
    ax.set_axisbelow(True)
    ax.invert_yaxis()
d=pd.read_csv(root/"macro.csv")
d=d[d.dataset=="lowpass"].set_index("method").loc[["raw","kf10","multi","kf10+lp","multi+lp"]]
x=d.track_rmse_m*100
axes[0].barh(range(5),x,color=["#8092a0",ink,ink,teal,teal],height=.5)
for i,v in enumerate(x):
    axes[0].text(v+.45,i,f"{v:.2f}",va="center",fontsize=9,color=ink)
axes[0].set_yticks(range(5),["Delayed","KF","Multi","KF + LP","Multi + LP"])
axes[0].set_xlim(0,27)
axes[0].set_title("A    Tracking error (cm)",loc="left",color=ink,pad=20,fontsize=12,fontweight="bold")
axes[0].set_xlabel("Lower is better",color=ink,labelpad=9)
ax=axes[1]
ax.set_title("B    Timestamp advantage (%)",loc="left",color=ink,pad=20,fontsize=12,fontweight="bold")
ax.axvline(0,color=ink,lw=.8)
for i,(_,r) in enumerate(a.iterrows()):
    ax.plot([r.ci_low,r.ci_high],[i,i],color=teal,lw=2)
    ax.scatter(r.improvement_pct,i,color=teal,s=28,zorder=3)
    ax.text(max(r.ci_high+.08,.10),i,f"{r.improvement_pct:+.3f}",va="center",fontsize=9,color=ink)
ax.set_yticks(range(5),["Fixed 20","Fixed 50","FIFO 20","FIFO 50","Switching"])
ax.set_xlim(min(-1,a.ci_low.min()-.6),max(2,a.ci_high.max()*1.35))
ax.set_ylim(4.55,-.55)
ax.set_xlabel("Positive favors source timestamps",color=ink,labelpad=9)
fig.subplots_adjust(top=.80,left=.12,right=.955,bottom=.255)
fig.text(.035,.06,"A   Mean tracking RMSE on seeds 401–424. LP adds filtered residual correction.   B   KF + LP vs calibrated mean lag on seeds 601–624.",fontsize=9,color=ink)
fig.text(.035,.02,"Intervals use 20,000 paired bootstrap resamples of 24 paths. Simulation only. KF denotes KF10.",fontsize=9,color=ink)
fig.savefig(root/"comparison.png",dpi=150)
