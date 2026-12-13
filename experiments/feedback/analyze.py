"""Evaluate matched delayed-feedback interventions. Run from this directory."""
from pathlib import Path
import sys, math, json
import numpy as np
import pandas as pd

R=Path('results')
K=['seed','profile']
A=K+['action']
SYN=['slow','burst']
PROFILES=SYN+['relay','tail','wind','zero']
SETS={'both':SYN,**{p:[p] for p in PROFILES}}
MODELS=['geometry','history','recent','history_state','full']
RULES=['bare','fixed2','legacy',*MODELS,'oracle']
TEST=range(1751,1901)

def save(d,name):
    d.to_csv(R/name,index=False,float_format='%.13g',
             compression=dict(method='gzip',mtime=0) if name.endswith('gz') else None)

def read():
    if len(sys.argv)>1:
        def join(name):
            return pd.concat([pd.read_csv(Path(sys.argv[1])/x/(name+'.csv'))
                              for x in ['a','b']],ignore_index=True)
        maps,s=join('maps'),join('samples')
    else:
        maps,s=pd.read_csv(R/'maps.csv'),pd.read_csv(R/'samples.csv.gz')
    assert maps.seed.tolist()==list(range(1301,1901))
    assert not s.isna().any().any() and not s.duplicated(A+['arm','side']).any()
    assert set(s.side)=={0,1} and set(s.arm)=={'raw','kf10'}
    assert s.action.isin([0,1,2]).all()
    assert s.prefix_gap.min()>0 and s.min_ms.min()>1250 and s.zmin.min()>0
    assert (s.age>=0).all() and (s.gap>=.001).all()
    assert (s.nx**2+s.ny**2-1).abs().max()<1e-9
    prefix='age mean recent frac ex ey evx evy mx my mvx mvy fork_x fork_y prefix_gap'.split()
    assert s.groupby(K+['arm'])[prefix].nunique().max().max()==1
    assert s.groupby(['seed','action','side'])[['gap','time','nx','ny','speed']].nunique().max().max()==1
    assert s.groupby(['seed','arm','profile','action']).size().eq(2).all()
    schedule=pd.read_csv(R/'delays.csv',usecols=['seed','profile'])
    assert not schedule.duplicated().any()
    assert set(map(tuple,schedule.to_numpy()))=={(i,p) for i in maps.seed for p in (PROFILES if i>1750 else SYN)}
    count=s.groupby(K+['arm']).size()
    for i,n in maps[['seed','branches']].values:
        for p in PROFILES if i>1750 else SYN:
            for arm in ('kf10','raw'):
                assert count.get((i,p,arm),0)==2*n
    assert s.groupby('seed').action.nunique().sum()==maps.branches.sum()
    assert s.groupby('seed').action.min().max()==0
    if len(sys.argv)>1:
        save(maps,'maps.csv')
        save(s,'samples.csv.gz')
    print('records',len(s)//2,'maps with candidates',maps.assign(split=np.searchsorted([1600,1750],maps.seed)).groupby('split').branches.agg(['size','sum',lambda x:(x>0).sum()]))
    s['loss']=s.gap-s.actual
    return s

def features(s,method):
    # Only reference and already delivered measurements can enter this function.
    x={k:s[k] for k in ('speed','time','gap','nx','ny')}
    def project(a,b): return a*s.nx+b*s.ny
    for j in range(5):
        ax,ay=s[f'ax{j}'],s[f'ay{j}']
        x[f'p{j}']=project(ax,ay)
        x[f'q{j}']=project(ax*abs(ax),ay*abs(ay))
    ages=[] if method=='geometry' else ['mean']
    if method in ('full','recent'): ages+=['age','recent','frac']
    base=list(x)
    for a in ages:
        x[a]=s[a]
        for k in base: x[a+'*'+k]=s[a]*x[k]
    if method in ('history_state','full'):
        for k in ['e','ev','m','mv']:
            h=project(s[k+'x'],s[k+'y'])
            x[k]=h
            for a in ages:x[a+'*'+k]=s[a]*h
    return pd.DataFrame(x)

def fit(s,method):
    frame=features(s,method)
    x=frame.to_numpy()
    train=(s.seed<=1600).to_numpy()
    cal=s.seed.between(1601,1750)
    mu=x[train].mean(0)
    sd=x[train].std(0).clip(1e-10)
    z=(x-mu)/sd
    t=z[train]
    y=s.loss.to_numpy()[train]
    w=np.linalg.solve(t.T@t+5*np.eye(t.shape[1]),t.T@(y-y.mean()))
    pred=z@w+y.mean()
    score=(s.loss-pred)[cal].groupby(s.seed).max()
    rank=math.ceil(.95*(len(score)+1))
    q=np.sort(score)[rank-1]
    params=dict(columns=list(frame),mu=mu.tolist(),sd=sd.tolist(),weights=w.tolist(),
                intercept=y.mean(),q=q,n=len(score),rank=rank)
    return pred,np.maximum(0,pred+q),params

def choose(s,rule):
    # Filter on both pillars before joining with physical outcomes.
    eligible=(s.gap>s.margin).groupby([s[k] for k in A]).all().rename('eligible')
    branch=s.groupby(A).agg(clearance=('actual','min'),crosses=('crosses','first'),inside=('inside','first'))
    branch['touch']=branch.clearance<=0
    branch['safe']=~branch.touch & branch.crosses.eq(1)&branch.inside.eq(1)
    if rule=='oracle':eligible=branch.safe
    choices=branch[eligible].reset_index().sort_values('action').drop_duplicates(K).set_index(K)
    idx=pd.MultiIndex.from_product([TEST,PROFILES],names=K)
    r=choices.reindex(idx)
    r['missing']=~idx.isin(branch.index.droplevel('action'))
    r['reject']=r.action.isna() & ~r.missing
    r['safe']=r.safe.eq(True)
    r['touch']=r.touch.eq(True)
    r['bypass']=r.action.notna() & ~r.safe & ~r.touch
    assert r[['safe','touch','bypass','reject','missing']].sum(axis=1).eq(1).all()
    return r.reset_index()

def ci(d):
    v=d.dropna().to_numpy(dtype=float)
    rng=np.random.default_rng(200123)
    lo,hi=np.quantile(v[rng.integers(len(v),size=(10000,len(v)))].mean(1),[.025,.975])
    return v.mean(),lo,hi,len(v)

def mechanism(s,arm):
    # Δloss = actual clearance at zero delay minus delayed clearance.
    d=s[(s.action==0)&(s.seed>1750)].copy()
    for col in ('err_norm','err_proj'):
        d[col+'_gap']=d.gap-d[col]
    g=d.groupby(K)[['gap','actual','err_norm_gap','err_proj_gap']].min()
    zero=g.xs('zero',level=1)
    rows=[]
    for p in ['slow','burst','relay','tail']:
        b=g.xs(p,level=1)
        v=1000*(zero-b)
        mean,lo,hi,n=ci(v.actual)
        rows.append(dict(arm=arm,profile=p,maps=n,mean_loss_mm=mean,lo=lo,hi=hi,
                         p05_mm=v.actual.quantile(.05),p95_mm=v.actual.quantile(.95),
                         worse=(v.actual>0).sum(),new_touch=((zero.actual>0)&(b.actual<=0)).sum(),
                         avoided_touch=((zero.actual<=0)&(b.actual>0)).sum(),
                         zero_touch=(zero.actual<=0).sum(),delayed_touch=(b.actual<=0).sum(),
                         norm_mae_mm=abs(v.actual-v.err_norm_gap).mean(),
                         projection_mae_mm=abs(v.actual-v.err_proj_gap).mean(),
                         no_change_mae_mm=abs(v.actual).mean()))
    return rows

def main():
    data=read()
    summaries,comparisons,decisions,preds,mech,calibration=[],[],[],[],[],[]
    models={}
    for arm in ['raw','kf10']:
        s=data[data.arm==arm].reset_index(drop=True)
        mech.extend(mechanism(s,arm))
        models[arm]={}
        group={}
        for rule in RULES:
            if rule in MODELS:
                s['prediction'],s['margin'],par=fit(s,rule)
                models[arm][rule]=par
                calibration.append(dict(arm=arm,rule=rule,n=par['n'],rank=par['rank'],q_mm=par['q']*1000))
            else:
                s['prediction']=np.nan
                s['margin']={'fixed2':.02,'legacy':s.legacy}.get(rule,0.)
            t=s[s.seed>1750].copy()
            r=choose(t,rule)
            decisions.append(r.assign(arm=arm,rule=rule))
            if rule!='oracle':
                preds.append(t[A+['side','arm','gap','loss','prediction','margin']].assign(rule=rule))
            t['mae_mm']=abs(t.loss-t.prediction)*1000
            t['covered']=t.loss<=t.margin
            for label,profiles in SETS.items():
                u=t[t.profile.isin(profiles)]
                v=r[r.profile.isin(profiles)]
                gm=u.groupby('seed').agg(mae_mm=('mae_mm','mean'),covered=('covered','all'))
                outcomes=['safe','touch','bypass','reject','missing']
                gm=v.groupby('seed')[outcomes].mean().join(gm)
                group[rule,label]=gm
                offered=v.action.count()
                summaries.append(dict(arm=arm,rule=rule,suite=label,n=len(v),offered=offered,
                    **v[outcomes].sum().to_dict(),safe_pct=v.safe.mean()*100,
                    touch_given_offer_pct=100*v.touch.sum()/offered if offered else np.nan,
                    coverage_pct=100*gm.covered.mean() if rule!='oracle' else np.nan,
                    evaluable=gm.covered.count(),mae_mm=gm.mae_mm.mean()))
        for label in SETS:
            for baseline in ['geometry','history','recent','history_state','fixed2','legacy','bare']:
                for metric in ['safe','touch','reject','mae_mm']:
                    if metric=='mae_mm' and baseline not in MODELS:continue
                    diff=group['full',label][metric]-group[baseline,label][metric]
                    delta,lo,hi,n=ci(diff if metric=='mae_mm' else 100*diff)
                    comparisons.append(dict(arm=arm,suite=label,baseline=baseline,
                        metric=metric if metric=='mae_mm' else metric+'_pp',delta=delta,lo=lo,hi=hi,n=n))
    save(pd.DataFrame(summaries),'summary.csv')
    save(pd.DataFrame(comparisons),'contrasts.csv')
    save(pd.DataFrame(mech),'mechanism.csv')
    save(pd.DataFrame(calibration),'calibration.csv')
    save(pd.concat(preds),'predictions.csv.gz')
    save(pd.concat(decisions),'choices.csv.gz')
    (R/'models.json').write_text(json.dumps(models,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
