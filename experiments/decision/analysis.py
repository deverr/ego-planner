"""Matched effects, and the best safety/clearance attainable under common actions."""
from dataset import *
from functools import lru_cache
import json

@lru_cache(maxsize=10)
def weights(n):
    return np.random.default_rng(750121).multinomial(n,np.ones(n)/n,10000)/n

def stats(z,names):
    m=z.groupby(level='seed').mean().to_numpy(float)
    lo,hi=np.quantile(weights(len(m))@m,[.025,.975],axis=0)
    return {key+s:v for j,key in enumerate(names) for s,v in
            [('',m[:,j].mean()),('_lo',lo[j]),('_hi',hi[j])]}

def evaluate(split,q,b,o,m):
    """q: one chosen action per method. b: all counterfactual outcomes."""
    third=split=='third'
    classes=[['steady','flip'],['quiet','onset']]
    if third:
        classes[0].append('stop')
        classes[1].append('other')
    summaries,contrasts,blocks=[],[],[]
    for cond,part in [('all',q)]+list(q.groupby('event')):
        table={}
        for rule,y in part.groupby('rule'):
            y=y.set_index(K).sort_index()
            table[rule]=y
            worst=y.actual.groupby(['seed','profile',y.index.get_level_values('event').isin(classes[0])]).transform('min')
            summaries.append(dict(split=split,event=cond,rule=rule,maps=y.index.get_level_values('seed').nunique(),
                      n=len(y),hits=y.touch.sum(),touch_pct=100*y.touch.mean(),mean_mm=y.actual.mean()*1000,
                      tail05_mm=y.actual.quantile(.05)*1000,worst_mm=worst.mean()*1000,
                      slowed=(y.action>=4).sum(),cross_ms=y.cross_ms.mean()))
        tests=[('t1450','t1250'),('t1450','clear'),('tree1450','tree1250'),('tree1450','t1450'),
               ('robust','tree1450'),('robust','t1450'),('robust','always'),('tree1450','tree_no_clock'),
               ('tree1450','tree_mask1250')] if third else [
                ('t1500',x) for x in ('t1250','clear','geo','frozen','state','no_clock','t1450','mask1250','tree1500','oracle')]+[
                ('tree1500','tree1250'),('t1450','t1250')]
        for name,base in tests:
            u,v=table[name],table[base]
            diff=pd.DataFrame(dict(touch=100*(u.touch.astype(int)-v.touch.astype(int)),
                   gap=(u.actual-v.actual)*1000,time=u.cross_ms-v.cross_ms))
            if cond=='all':
                idx=['seed','profile',u.index.get_level_values('event').isin(classes[0])]
                diff['worst']=1000*(u.actual.groupby(idx).transform('min')-v.actual.groupby(idx).transform('min'))
            contrasts.append(dict(split=split,event=cond,rule=name,baseline=base,
                introduced=(u.touch&~v.touch).sum(),prevented=(~u.touch&v.touch).sum(),
                **stats(diff,['touch_pp','clearance_mm','time_ms','worst_mm'][:len(diff.columns)])))
    # Within each group the planner would have to choose ONE common action if hidden.
    for g,events in enumerate(classes):
        a=b[b.event.isin(events)].pivot(index=['seed','profile','action'],columns='event',values='actual')
        assert not a.isna().any().any()
        keys=['seed','profile']
        best=a.groupby(level=keys).max().min(axis=1)*1000
        common=a.min(axis=1).groupby(level=keys).max()*1000
        assert ((best-common)>=-1e-8).all()
        observed=o[o.event==events[0]].set_index(keys).sort_index().join(m.set_index('seed').change_ms,on='seed')
        z=pd.DataFrame(dict(foresight_mm=best,common_mm=common,tax_mm=best-common))
        hits=(a<=0).astype(int)
        z['oracle_hits']=hits.groupby(level=keys).min().sum(axis=1)
        z['common_hits']=hits.sum(axis=1).groupby(level=keys).min()
        z['group']=events[1]
        for t in T:
            z['hidden'+str(t)]=t-observed['age'+str(t)]<=observed.change_ms
        for rule,y in q[q.event.isin(events)].groupby('rule'):
            if rule=='oracle':continue
            if rule in ['clear','geo','frozen']:cut=1250
            elif rule.startswith('tree_mask'):cut=1250
            elif rule[-4:].isdigit():cut=int(rule[-4:])
            else:cut=1450 if third else 1500
            hidden=z['hidden'+str(cut)]
            y=y.groupby(keys)
            assert not (hidden & (y.action.nunique()>1)).any()
            limit=np.where(hidden,z.common_hits,z.oracle_hits)
            assert (y.touch.sum()>=limit).all()
            assert (y.actual.min()*1000<=np.where(hidden,common,best)+1.e-7).all()
        blocks.append(z.reset_index().assign(split=split))
    return pd.DataFrame(summaries),pd.DataFrame(contrasts),pd.concat(blocks,ignore_index=True)

def main():
    outputs=[]
    for third in [False,True]:
        p='third_' if third else ''
        m,r,o,d=read(extra=third)
        q=pd.read_csv(R/(p+'choices.csv.gz'))
        b=pd.read_csv(R/(p+'branches.csv.gz'))
        for split in (['third'] if third else ['test','shift']):
            ids=m.seed if third else SPLITS[split]
            outputs.append(evaluate(split,q[q.seed.isin(ids)],b[b.seed.isin(ids)],o[o.seed.isin(ids)],m))
    for i,n in enumerate(['summary.csv','contrasts.csv','tax.csv.gz']):
        z=pd.concat([d[i] for d in outputs],ignore_index=True)
        save(z,n)
    curves=[]
    for (split,group),u in z.groupby(['split','group']):
        for t in T:
            hidden=u['hidden'+str(t)]
            for mm in range(41):
                blocked=(u.foresight_mm<=mm)
                conflict=(u.common_mm<=mm)&~blocked
                curves.append(dict(split=split,group=group,cut=t,reserve_mm=mm,n=len(u),
                        impossible_even_with_foresight=blocked.sum(),conflict=conflict.sum(),
                        hidden_conflict=(conflict&hidden).sum(),hidden=hidden.sum(),
                        bound_hits_at_zero=np.where(hidden,u.common_hits,u.oracle_hits).sum(),
                        tax_mm=u.tax_mm.mean(),p95_mm=u.tax_mm.quantile(.95),
                        hidden_tax_mm=(u.tax_mm*hidden).mean()))
    save(pd.DataFrame(curves),'frontier.csv')
if __name__=='__main__':main()
