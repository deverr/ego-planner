"""Precomputed missions, offline admission only. Evaluate on new map IDs."""
from analyze import *
import math
def trials(prefix):
    x=pd.read_csv(R/(prefix+'trials.csv.gz'))
    x['actual']=np.minimum(x.actual0,x.actual1)
    x['loss']=x.gap-x.actual
    return x

def main():
    c=trials('variable_')
    t=trials('holdout_')
    assert c.seed.nunique()==140 and t.seed.nunique()==120 and set(c.seed).isdisjoint(t.seed)
    rows,details=[],[]
    for (arm,method),x in c.groupby(['arm','method']):
        h=t[(t.arm==arm)&(t.method==method)].copy()

        for policy in ['steady','all','fixed20','none']:
            scores=x[x.event.isin(['steady','quiet']) if policy=='steady' else x.event.isin(EVENTS)].groupby('seed').loss.max()
            rank=math.ceil(.95*(len(scores)+1))
            q={'fixed20':.02,'none':0}.get(policy,max(0.,np.sort(scores)[rank-1]))
            h['accept']=h.gap>q
            h['hit']=h.accept&(h.actual<=0)
            h['safe']=h.accept&(h.actual>0)&h.inside.eq(1)&h.crosses.eq(1)
            assert h.groupby(['seed','profile',h.event.isin(['steady','stop','flip'])]).accept.nunique().eq(1).all()
            assert (h.hit<= (h.loss>q)).all()
            for event in ['all']+EVENTS:
                u=h if event=='all' else h[h.event==event]
                group=u.groupby('seed').loss.max()
                rows.append(dict(arm=arm,method=method,policy=policy,event=event,margin_mm=1000*q,
                    maps=len(group),covered=(group<=q).sum(),coverage_pct=100*(group<=q).mean(),
                    n=len(u),offered=u.accept.sum(),rejected=(~u.accept).sum(),touch=u.hit.sum(),safe=u.safe.sum(),
                    safe_pct=100*u.safe.mean(),hit_given_offer_pct=100*u.hit.sum()/u.accept.sum() if u.accept.any() else np.nan))
            details.append(h[IDX+['gap','actual','accept','hit','safe']].assign(policy=policy,q=q))
    save(pd.DataFrame(rows),'margins.csv')
    save(pd.concat(details),'admission.csv.gz')
if __name__=='__main__':main()
