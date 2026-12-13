"""Conditional changes with exactly matched observations up to the decision."""
from analyze import *
out=[]
for prefix in ['','variable_','holdout_']:
    d=read(None,prefix!='',prefix=='holdout_')
    key=['seed','profile']
    for (suite,arm,method),x in d.groupby(['suite','arm','method']):
        for old,new in [('steady','flip'),('steady','stop'),('quiet','onset')]:
            if new not in set(x.event):continue
            a=x[x.event==old].set_index(key).sort_index()
            b=x[x.event==new].set_index(key).sort_index()
            assert a[['action','gap','fork_y','estimate']].equals(b[['action','gap','fork_y','estimate']])
            delta=(a.clearance-b.clearance)*1000
            w=delta.groupby(level=0).mean()
            low,high=np.quantile(weights(len(w))@w.to_numpy(),[.025,.975])
            out.append(dict(suite=suite,arm=arm,method=method,prior=old,change=new,n=len(a),
                   avg_extra_loss_mm=w.mean(),lo=low,hi=high,median_mm=delta.median(),
                   p95_mm=delta.quantile(.95),new_touch=(~a.touch & b.touch).sum(),
                   avoided=(a.touch & ~b.touch).sum(),both_touch=(a.touch&b.touch).sum()))
save(pd.DataFrame(out),'paired.csv')
