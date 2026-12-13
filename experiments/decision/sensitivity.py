"""Nested action sets, frozen ridge, same maps and disturbances."""
from third import side_data
from model import *
from analysis import stats

def dense(folder):
    m,r,o,d=read(folder,True,True)
    ref,r0,o0,d0=read(extra=True)
    def equal(a,b,keys):
        pd.testing.assert_frame_equal(a.set_index(keys).sort_index(),b.set_index(keys).sort_index(),
                                      rtol=1e-11,atol=1e-12,check_dtype=False)
    equal(m.drop(columns='branches'),ref.drop(columns='branches'),['seed'])
    equal(r[r.action<7],r0,['seed','action','side'])
    equal(o,o0,K)
    equal(d[d.action<7],d0,AK)
    y=side_data(r,o,d)
    out=y[AK].drop_duplicates().reset_index(drop=True)
    models=json.loads((R/'coefficients.json').read_text())
    for t in (1250,1450):
        k='t'+str(t)
        a=features(y,t,'full')
        assert list(a)==models[k]['columns']
        pred=predict(np.column_stack(list(a.values())),models[k])
        out[k]=(y.gap.to_numpy()-pred).reshape(-1,2).min(axis=1)
    out['clear']=y.gap.to_numpy().reshape(-1,2).min(axis=1)
    b,q=choose(out,d)
    save(q,'dense_choices.csv.gz')
    return m,o,b,q

def summary(tag,m,o,b,q):
    groups=['seed','profile','prior']
    change=m.set_index('seed').change_ms
    primary=m.set_index('seed').primary
    for x in (b,o,q):
        x['prior']=x.event.isin(['steady','flip','stop'])
    a=b.pivot(index=groups+['action'],columns='event',values='actual')
    assert a.count(axis=1).eq(3).all()
    full=a.groupby(level=groups).max().min(axis=1)
    common=a.min(axis=1).groupby(level=groups).max()
    hidden=o.assign(hidden=1450-o.age1450<=o.seed.map(change)).groupby(groups).hidden.first()
    hits=(a<=0).astype(int)
    oracle=hits.groupby(level=groups).min().sum(axis=1)
    joint=hits.sum(axis=1).groupby(level=groups).min()
    z=pd.DataFrame(dict(full=full*1000,penalty=1000*hidden*(full-common),
                        bound=oracle+hidden*(joint-oracle),oracle=oracle))
    for k in ['t1250','t1450','clear']:
        v=q[q.rule==k].groupby(groups)
        z[k]=v.touch.sum()
        z[k+'_gap']=1000*v.actual.min()
        if k=='t1450':
            assert not (hidden & (v.action.nunique()>1)).any()
            assert (z[k]>=z.bound).all()
    z['rescue']=z.index.get_level_values('seed').map(primary)==0
    assert not z.isna().any().any()
    z['pp']=100*(z.t1450-z.t1250)/3
    z['mm']=z.t1450_gap-z.t1250_gap
    for label,w in [('all',z),('primary',z[~z.rescue]),('fallback',z[z.rescue])]:
        yield dict(pool=tag,subset=label,n=len(w)*3,oracle=w.oracle.sum(),limit1450=w.bound.sum(),
                   penalty_mm=w.penalty.mean(),full_mm=w.full.mean(),clear=w.clear.sum(),
                   t1250=w.t1250.sum(),t1450=w.t1450.sum(),**stats(w[['pp','mm']],['pp','mm']))

if __name__=='__main__':
    m,o,b,q=dense(sys.argv[1] if len(sys.argv)>1 else None)
    rows=list(summary('dense',m,o,b,q))
    original=[pd.read_csv(R/('third_'+n)) for n in
              ['maps.csv','observations.csv.gz','branches.csv.gz','choices.csv.gz']]
    rows+=list(summary('original',*original))
    save(pd.DataFrame(rows),'sensitivity.csv')
