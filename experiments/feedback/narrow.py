"""Independent narrow-gate test. Load frozen coefficients; no fitting."""
from analyze import R, K, A, SYN, save, features, ci
import json,sys
from pathlib import Path
import numpy as np
import pandas as pd

confirm='--confirm' in sys.argv
if confirm:sys.argv.remove('--confirm')
prefix='confirm_' if confirm else 'narrow_'
test=range(2301,2501) if confirm else range(2001,2201)
profiles=SYN if confirm else SYN+['zero','d80','wind','tail']
index=pd.MultiIndex.from_product([test,profiles],names=K)
suites={'both':SYN,**{k:[k] for k in profiles}}
rules=['rank_geo','rank_history','rank_full','rank_legacy','fixed2','legacy','full','oracle']

target='rank_full'
baselines=['rank_geo','rank_history','rank_legacy','full','legacy','fixed2']
if confirm:
    rules=['rank_full','direction','screen','conservative','screen_history','direction_geo',
           'legacy','direction_legacy','oracle']
    target='screen'
    baselines=['rank_full','direction','legacy','direction_legacy','screen_history','direction_geo','conservative']

def read():
    if len(sys.argv)>1:
        def join(name):
            return pd.concat([pd.read_csv(Path(sys.argv[1])/x/(name+'.csv'))
                              for x in ['a','b']],ignore_index=True)
        maps,s=join('maps'),join('samples')
    else:
        maps,s=pd.read_csv(R/(prefix+'maps.csv')),pd.read_csv(R/(prefix+'samples.csv.gz'))
    assert maps.seed.tolist()==list(test)
    assert maps.width.between(.025,.105).all()
    assert s.groupby(['seed','arm','profile','action']).size().eq(2).all()
    assert s.groupby('seed').action.nunique().sum()==maps.branches.sum()
    assert s.groupby(['seed','action','side'])[['gap','time','nx','ny','speed']].nunique().max().max()==1
    assert (s.age>=0).all() and (s.gap>=.001).all()
    assert set(s.side)=={0,1} and not s.duplicated(A+['arm','side']).any()
    assert not s.isna().any().any() and s.prefix_gap.min()>0
    early=s[(s.min_ms<=1250)|(s.fork_x>=0)]
    assert early.profile.eq("tail").all() and early.inside.eq(0).all()
    print("Already past gate at decision",early[K+["arm"]].drop_duplicates().to_dict("records"))
    pre='age mean recent frac ex ey evx evy mx my mvx mvy fork_x fork_y prefix_gap'.split()
    assert s.groupby(K+['arm'])[pre].nunique().max().max()==1
    for arm in ['raw','kf10']:
        counts=s[s.arm==arm].groupby(K).size().reindex(index,fill_value=0)
        assert np.array_equal(counts,np.repeat(2*maps.branches,len(profiles)))
    if len(sys.argv)>1:
        save(maps,prefix+'maps.csv')
        save(s,prefix+'samples.csv.gz')
    print('flights',len(s)//2,'branches',maps.branches.value_counts().to_dict())
    return s

def predict(s,name,par):
    frame=features(s,name)
    assert list(frame)==par['columns']
    return (frame.to_numpy()-par['mu'])/par['sd'] @ par['weights'] + par['intercept']

def evaluate(s,model,rule):
    outcome=s.groupby(A).agg(actual=('actual','min'),crosses=('crosses','first'),inside=('inside','first'))
    outcome['touch']=outcome.actual<=0
    outcome['safe']=~outcome.touch & outcome.inside.eq(1)&outcome.crosses.eq(1)
    if rule=='oracle':
        pool=outcome[outcome.safe].reset_index()[A]
    else:
        typ={'screen':'full','conservative':'full','direction':'full','direction_geo':'geo',
             'direction_legacy':'legacy','screen_history':'history'}.get(rule,rule.removeprefix('rank_'))
        if typ in ('full','history'):
            m=predict(s,typ,model[typ])
            if rule=='conservative':m=m+model[typ]['q']
            if rule=='full':m=np.maximum(0,m+model[typ]['q'])
        else:
            m={'legacy':s.legacy,'fixed2':.02,'geo':0}[typ]
        pool=s.assign(score=s.gap-m).groupby(A).score.min().reset_index()
        if confirm and rule not in ('rank_full','legacy'):
            orientation=s.groupby(A).ny.prod().rename('product')
            pool=pool.join(orientation,on=A)
            pool=pool[pool['product']<0]
        if rule in ('screen','screen_history','conservative'):
            pool=pool[pool.score>0]
        if rule.startswith('rank_') or rule in ('screen','screen_history','conservative','direction','direction_geo'):
            pool=pool.sort_values(['score','action'],ascending=[False,True])
        else:
            pool=pool[pool.score>0]
    picked=pool.drop_duplicates(K).set_index(A).join(outcome).reset_index()
    d=picked.set_index(K).reindex(index)
    d['missing']=~index.isin(outcome.index.droplevel('action'))
    d['reject']=d.action.isna() & ~d.missing
    d['safe']=d.safe.eq(True)
    d['touch']=d.touch.eq(True)
    d['bypass']=d.action.notna() & ~d.safe & ~d.touch
    assert d[['safe','touch','bypass','reject','missing']].sum(axis=1).eq(1).all()
    return d.reset_index()

def main():
    data=read()
    models=json.loads((R/'models.json').read_text())
    rows,contrasts,all_choices=[],[],[]
    for arm,model in models.items():
        s=data[data.arm==arm].reset_index(drop=True)
        results={}
        for rule in rules:
            d=evaluate(s,model,rule)
            all_choices.append(d.assign(rule=rule,arm=arm))
            for label,ps in suites.items():
                v=d[d.profile.isin(ps)]
                counts=['safe','touch','bypass','reject','missing']
                rows.append(dict(arm=arm,rule=rule,suite=label,n=len(v),**v[counts].sum().to_dict(),
                                 safe_pct=v.safe.mean()*100,touch_pct=v.touch.mean()*100))
                results[rule,label]=v.groupby('seed')[counts].mean()
        for label in suites:
            for base in baselines:
                for metric in ('safe','touch'):
                    a=results[target,label][metric]
                    b=results[base,label][metric]
                    delta,lo,hi,n=ci(100*(a-b))
                    contrasts.append(dict(arm=arm,suite=label,baseline=base,metric=metric+'_pp',
                                          delta=delta,lo=lo,hi=hi,n=n))
    choices=pd.concat(all_choices)
    keys=['arm']+K
    feasible=choices[choices.rule=='oracle'].set_index(keys).safe.rename('any_safe')
    choices=choices.join(feasible,on=keys)
    diag=choices[choices.profile.isin(SYN)].groupby(['arm','rule','any_safe'])[['touch','safe','reject','bypass','missing']].sum()
    save(diag.reset_index(),prefix+'diagnostic.csv')
    save(choices,prefix+'choices.csv.gz')
    save(pd.DataFrame(rows),prefix+'summary.csv')
    save(pd.DataFrame(contrasts),prefix+'contrasts.csv')
if __name__=='__main__':main()
