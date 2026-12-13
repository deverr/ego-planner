"""Score each side with a single model shared across all delay treatments."""
from data import A,K,Q,R,read,save,geometry,events
import numpy as np
import pandas as pd
from sklearn.ensemble import HistGradientBoostingRegressor

def features(x):
    # No seeds, treatment IDs, queue profile, disturbance truth, actions, or actual state.
    f=x[['gap','speed','time','nx','ny']].copy()
    for j in range(5):
        for axis in 'xy':
            f[f'a{axis}{j}']=x['n'+axis]*x['a'+axis+str(j)]
    for u in ['e','ev','m','mv']:
        f[u]=x.nx*x[u+'x']+x.ny*x[u+'y']
    for col in ['page','pmean','precent','cage','cmean','crecent']:
        f[col]=x[col]
    return f

def model(x,y,quantile=False):
    kw=dict(loss='quantile',quantile=.9) if quantile else {}
    return HistGradientBoostingRegressor(max_leaf_nodes=15,max_iter=140,learning_rate=.08,
                   early_stopping=False,random_state=181,**kw).fit(x,y)

def fit(m,r,d,o):
    table=geometry(r,d)
    data=d[A+['actual0','actual1']].merge(r,on=['seed','action']).merge(o,on=K)
    data=data.sort_values(Q+['action','side']).reset_index(drop=True)
    train=data.seed<=6160
    assert train.sum()==len(d[d.seed<=6160])*10
    x=features(data)
    labels=1000*(data.gap-np.where(data.side==0,data.actual0,data.actual1))
    test=data[~train]
    assert np.array_equal(test.side.to_numpy().reshape(-1,2),np.tile([0,1],(len(test)//2,1)))
    out=test.iloc[::2][Q+['action']].reset_index(drop=True)
    out=out.merge(table,on=A,validate='m:1')
    assert out[Q+['action']].equals(test.iloc[::2][Q+['action']].reset_index(drop=True))
    for rule,cols in [('planner',list(x)[:-3]),('both',list(x)),('tail',list(x))]:
        est=model(x.loc[train,cols],labels[train],rule=='tail')
        pred=est.predict(x.loc[~train,cols])
        out[rule]=(1000*test.gap.to_numpy()-pred).reshape(-1,2).min(axis=1)
        print(rule,'trained on',train.sum(),'side observations',flush=True)
    out['fixed']=out.reference
    out['oracle']=out.actual
    choices=[]
    for k in ['fixed','planner','both','tail','oracle']:
        ok=out[k]>=out.groupby(Q)[k].transform('max')-1e-7
        y=out[ok].drop_duplicates(Q).copy()
        y['score']=y[k]
        y['rule']=k
        choices.append(y.drop(columns=['fixed','planner','both','tail','oracle']))
    q=pd.concat(choices,ignore_index=True)
    assert len(q)==240*90*5
    assert q[q.rule=='fixed'].groupby('seed').action.nunique().max()==1
    assert q[q.rule=='oracle'].groupby(K).actual.nunique().max()==1
    # A matched hidden future must always trigger the same decision.
    obs=o.merge(m[['seed','change_ms']],on='seed')
    hidden=obs.loc[1450-obs.page<=obs.change_ms,Q]
    h=q[q.rule!='oracle'].merge(hidden,on=Q)
    assert h.groupby(['rule','seed','C','P',h.event.isin(events[:3])]).action.nunique().max()==1
    save(q,'choices.csv.gz')
    save(out[Q+['action','planner','both','tail']],'scores.csv.gz')
if __name__=='__main__':fit(*read())
