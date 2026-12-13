"""Separate pending packets from future changes, then swap decisions within matched sets."""
from analysis import stats
from dataset import *
def main():
    records=[]
    for split,ids in [("test",SPLITS["test"]),("shift",SPLITS["shift"]),("third",range(5601,5761))]:
        p='third_' if split=='third' else ''
        def take(name):
            x=pd.read_csv(R/(p+name))
            return x[x.seed.isin(ids)].copy()
        m=take("maps.csv").set_index("seed")
        o=take("observations.csv.gz")
        q=take("choices.csv.gz")
        b=take("flights.csv.gz")
        b['actual']=b[['actual0','actual1']].min(axis=1)
        for x in (o,q,b):
            x['group']=np.where(x.event.isin(['steady','flip','stop']),'flip','onset')
        g=['seed','profile','group']
        for rule in (['t1450','tree1450'] if p else ['t1500','tree1500','t1450']):
            cutoff=int(rule[-4:])
            baseline=rule[:-4]+'1250'
            y=q[q.rule==rule]
            z=q[q.rule==baseline]
            # Uniform random reassignment of the chosen actions across each
            # matched set. Every permutation has the same mean action mix.
            mix=y[g+['action']].merge(b[g+['action','actual']],on=g+['action'])
            assert len(mix)==len(y)*(3 if p else 2)
            def measure(a):
                return a.assign(hit=100.*(a.actual<=0),gap=1000.*a.actual).groupby(g)[['hit','gap']].mean()
            new,old,swap=map(measure,[y,z,mix])
            change=o.seed.map(m.change_ms)
            obs=o[g].assign(status=np.select([change>=cutoff,change>=cutoff-o['age'+str(cutoff)]],
                                              ['future','queued'],default='received'))
            status=obs.drop_duplicates().set_index(g).status
            assert status.index.is_unique
            effect=(new-old).join((new-swap).add_prefix('match_')).join((swap-old).add_prefix('mix_'))
            effect=effect.join(status)
            assert not effect.isna().any().any()
            assert np.allclose(effect.loc[effect.status!='received',['match_hit','match_gap']],0)
            for k,sub in [('all',effect)]+list(effect.groupby('status')):
                v=sub.drop(columns='status')
                # Both profiles and both groups per map have the same visibility per profile.
                # In subgroups, average within map before averaging over maps.
                records.append(dict(split=split,rule=rule,early=baseline,status=k,groups=len(sub),
                                    maps=sub.index.get_level_values('seed').nunique(),**stats(v,v.columns)))
    save(pd.DataFrame(records),'swaps.csv')
    z=pd.read_csv(R/'tax.csv.gz')
    z['change_ms']=z.seed.map(pd.concat([pd.read_csv(R/(p+'maps.csv')) for p in ('','third_')]).set_index('seed').change_ms)
    out=[]
    for split,x in z.groupby('split'):
        for t in T:
            future=x.change_ms>=t
            pending=x['hidden'+str(t)]&~future
            assert not (future&~x['hidden'+str(t)]).any()
            # Costs averaged over ALL groups, so these terms add to the total.
            cost=x.tax_mm
            metrics=pd.DataFrame(dict(future_mm=future*cost,pending_mm=pending*cost,
                       total_mm=(future|pending)*cost,common_mm=x.foresight_mm-(future|pending)*cost,
                       full_mm=x.foresight_mm,extra_hits=(future|pending)*(x.common_hits-x.oracle_hits)))
            metrics.index=x.seed
            out.append(dict(split=split,cut=t,groups=len(x),future=future.sum(),pending=pending.sum(),
                            available=(~(future|pending)).sum(),
                            **{f'{label}_conflict_{threshold}':int((mask & (x.common_mm<=threshold)
                                  & (x.foresight_mm>threshold)).sum())
                               for label,mask in [('pending',pending),('future',future)]
                               for threshold in (0,20)},**stats(metrics,metrics.columns)))
    save(pd.DataFrame(out),'decomposition.csv')
if __name__=='__main__':main()
