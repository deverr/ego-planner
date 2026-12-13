"""Matched time and path decisions; only oracle rules see flight outcomes."""
from model import *
from functools import lru_cache
suites={'both':['slow','burst'],'slow':['slow'],'burst':['burst'],'wind':['wind']}
rules=['gap','legacy','geometry','history','history_state','recent','full',
       'transfer_history','transfer_full','no_brake','prefer_brake','oracle','oracle_fast']
@lru_cache(maxsize=10)
def weights(n):
    return np.random.default_rng(78256).multinomial(n,np.ones(n)/n,size=10000)/n

def interval(x):
    v=x.dropna().to_numpy(float)
    if not len(v):return (np.nan,)*3+(0,)
    lo,hi=np.quantile(weights(len(v))@v,[.025,.975])
    return v.mean(),lo,hi,len(v)

def score(s,prefix=''):
    models=json.loads((R/'models.json').read_text())
    transfer=json.loads((R/'frozen.json').read_text())
    d=s[A+['side','gap','actual','legacy','cross_ms','plane_v','inside','crosses','planned_ms']].copy()
    d['loss']=s.gap-s.actual
    for rule in names+['transfer_history','transfer_full']:
        key=rule.removeprefix('transfer_')
        bank=transfer if rule.startswith('transfer_') else models
        for arm in arms:
            m=s.arm==arm
            d.loc[m,rule]=predict(s.loc[m],key,bank[arm][key])
    save(d,prefix+'side_predictions.csv.gz')
    by=d.groupby(A)
    b=by.agg(clearance=('actual','min'),cross_ms=('cross_ms','first'),planned_ms=('planned_ms','first'),
             v=('plane_v','first'),inside=('inside','first'),crosses=('crosses','first'))
    b['safe']=(b.clearance>0)&(b.inside==1)&(b.crosses==1)
    b['touch']=b.clearance<=0
    b['bypass']=~(b.safe|b.touch)
    b['gap']=by.gap.min()
    for method in names+['legacy','transfer_history','transfer_full']:
        b[method]=d.assign(residual=d.gap-d[method]).groupby(A).residual.min()
    b=b.reset_index()
    b['brake']=b.action>=4
    b['dual']=b.groupby(K).brake.transform('nunique').eq(2)
    b['oracle']=b.clearance
    q=b[~b.brake].groupby(K).clearance.max()
    b=b.join(q.rename('oracle_fast'),on=K)
    save(b,prefix+'branches.csv.gz')
    return b,d

def select(b,method):
    z=b.copy()
    if method in ('no_brake','oracle_fast','prefer_brake'):
        # A singleton category is never rejected for lack of a counterpart.
        z=z[~z.dual|z.brake.eq(method=='prefer_brake')].copy()
        field='oracle' if method=='oracle_fast' else 'full'
    else:field=method
    z['score']=z[field]
    # Treat sub-nanometre differences as ties, then take the first action.
    z=z[z.score>=z.groupby(K).score.transform('max')-1e-9]
    z=z.sort_values('action').drop_duplicates(K).sort_values(K)
    return z[K+['action','score','clearance','safe','touch','bypass','brake','dual','cross_ms','planned_ms','v']]

def summary(b,d,maps,prefix=''):
    results=[]
    idx=pd.MultiIndex.from_product([maps.seed,arms,['slow','burst','wind']],names=K)
    for rule in rules:
        z=select(b,rule)
        z['rank']=z.groupby(['arm','profile']).score.rank(method='first')
        z['count']=z.groupby(['arm','profile']).score.transform('size')
        for pct in ([0] if rule.startswith('oracle') else [0,10]):
            u=z.set_index(K).reindex(idx)
            u['missing']=u.action.isna()
            u['reject']=u['rank']<=np.floor(u['count']*pct/100)
            u['fly']=~(u.missing|u.reject)
            for key in ['touch','safe','bypass','brake']:
                u[key]=u[key].eq(True)&u.fly
            for key in ['clearance','cross_ms','planned_ms','v']:
                u.loc[~u.fly,key]=np.nan
            assert u[['touch','safe','bypass','missing','reject']].sum(axis=1).eq(1).all()
            results.append(u.reset_index().assign(rule=rule,budget=pct))
    allrows=pd.concat(results,ignore_index=True)
    save(allrows,prefix+'choices.csv.gz')
    out,ci,err=[],[],[]
    for arm in arms:
        for suite,profs in suites.items():
            f=d[(d.arm==arm)&d.profile.isin(profs)]
            for method in names+['transfer_history','transfer_full']:
                ae=1000*abs(f[method]-f.loss)
                err.append(dict(arm=arm,suite=suite,rule=method,mae_mm=ae.groupby(f.seed).mean().mean(),
                                p95_mm=ae.quantile(.95)))
            r=allrows[(allrows.arm==arm)&allrows.profile.isin(profs)]
            tables={}
            for (pct,method),u in r.groupby(['budget','rule']):
                out.append(dict(arm=arm,suite=suite,budget=pct,rule=method,n=len(u),
                    **u[['fly','safe','touch','bypass','missing','reject','brake']].sum().to_dict(),
                    clearance_mm=1000*u.clearance.mean(),p05_mm=1000*u.clearance.quantile(.05),
                    cross_ms=u.cross_ms.mean(),plane_v=u.v.mean(),touch_given_fly_pct=100*u.touch.sum()/u.fly.sum()))
                tables[pct,method]=u.set_index(['seed','profile']).sort_index()
            for (pct,method),v in tables.items():
                if method=='full':continue
                u=tables[pct,'full']
                if method in ('no_brake','prefer_brake','oracle_fast'):
                    if pct:continue
                    m=u.dual.eq(True)
                    u,v=u[m],v[m]
                for key,factor,unit in [('safe',100,'pp'),('touch',100,'pp'),('clearance',1000,'mm'),('cross_ms',1,'ms')]:
                    if pct and key in ('clearance','cross_ms'):continue
                    diff=(u[key].astype(float)-v[key].astype(float))*factor
                    delta,lo,hi,n=interval(diff.groupby(level=0).mean())
                    ci.append(dict(arm=arm,suite=suite,baseline=method,budget=pct,metric=key,
                                   unit=unit,maps=n,delta=delta,lo=lo,hi=hi))
    save(pd.DataFrame(out),prefix+'summary.csv')
    save(pd.DataFrame(ci),prefix+'contrasts.csv')
    save(pd.DataFrame(err),prefix+'errors.csv')

if __name__=='__main__':
    maps,s=inputs('test',sys.argv[1] if len(sys.argv)>1 else None)
    b,d=score(s)
    summary(b,d,maps)
