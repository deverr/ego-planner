"""Finite branch lower bound on hits with an unobserved binary future."""
from dataset import *

def bound(b,m,o,q,split):
    pairs=[]
    for first,second in [('steady','flip'),('quiet','onset')]:
        keys=['seed','profile']
        a=b[b.event==first].set_index(keys+['action']).sort_index()
        c=b[b.event==second].set_index(keys+['action']).sort_index()
        assert a.index.equals(c.index)
        ua=a.touch.groupby(level=keys).min().astype(int)
        uc=c.touch.groupby(level=keys).min().astype(int)
        joint=(a.touch.astype(int)+c.touch.astype(int)).groupby(level=keys).min()
        conflict=joint-ua-uc
        assert conflict.isin([0,1]).all()
        act=q.pivot(index=keys,columns=['event','rule'],values='action')
        obs=o[o.event==first].set_index(keys)
        for t in T:
            z=pd.DataFrame(dict(uncorrectable=ua+uc,joint=joint,conflict=conflict))
            z=z.join(m.set_index('seed')[['change_ms','primary','width']],on='seed')
            z['stamp_ms']=t-obs.loc[z.index,'age'+str(t)]
            z['hidden']=z.stamp_ms<=z.change_ms
            z['bound_hits']=ua+uc+z.hidden.astype(int)*conflict
            z['lost']=z.bound_hits-z.uncorrectable
            # Same source histories must imply the same action.
            for policy in ['t'+str(t)]+(['tree'+str(t)] if t in (1250,1500) else []):
                diff=act[first,policy]!=act[second,policy]
                assert not (diff&z.hidden).any()
                hits=q[q.rule.eq(policy)&q.event.isin([first,second])].groupby(keys).touch.sum()
                assert (hits>=z.bound_hits).all()
                if policy=='t'+str(t):
                    z['different']=diff
                    z['observed_hits']=hits
            pairs.append(z.reset_index().assign(split=split,pair=second,cut=t))
    return pd.concat(pairs,ignore_index=True)

def main():
    m,_,o,_=read()
    b=pd.read_csv(R/'branches.csv.gz')
    q=pd.read_csv(R/'choices.csv.gz')
    rows=[]
    for k in ('test','shift'):
        ids=SPLITS[k]
        rows.append(bound(b[b.seed.isin(ids)],m,o,q[q.seed.isin(ids)],k))
    v=pd.concat(rows,ignore_index=True)
    save(v,'pairs.csv.gz')
    v['narrow']=v.width<.055
    agg=dict(n=('hidden','size'),hidden=('hidden','sum'),unavoidable=('uncorrectable','sum'),
             conflicts=('conflict','sum'),hidden_conflicts=('lost','sum'),min_hits=('bound_hits','sum'),
             policy_hits=('observed_hits','sum'),decisions_changed=('different','sum'))
    out=[]
    for pair in ['all','flip','onset']:
        z=v if pair=='all' else v[v.pair==pair]
        out.append(z.groupby(['split','cut']).agg(**agg).reset_index().assign(pair=pair))
    save(pd.concat(out),'limits.csv')
    save(v.groupby(['split','primary','narrow','cut']).agg(**agg).reset_index(),'limits_strata.csv')
if __name__=='__main__':main()
