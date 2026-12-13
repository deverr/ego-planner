from data import *
import sys
from functools import lru_cache

@lru_cache(maxsize=6)
def weights(n):
    rng=np.random.default_rng(27669+n)
    assert n%6==0
    w=np.empty((10000,n))
    for j in range(6):
        w[:,j::6]=rng.multinomial(n//6,np.ones(n//6)*6/n,10000)/n
    return w

def stats(a,b):
    z=(a-b).groupby(level='seed').mean()
    assert not z.isna().any().any()
    x=z.to_numpy()
    lo,hi=np.quantile(weights(len(z))@x,[.025,.975],axis=0)
    return {k+s:v for j,k in enumerate(z.columns) for s,v in
           [('',x[:,j].mean()),('_lo',lo[j]),('_hi',hi[j])]}

def endpoints(m,d):
    d=d.copy()
    d['gap']=d[['g0','g1']].min(axis=1)*1000
    d['bias']=500*(d.g1-d.g0).abs()
    d['hit']=100*(d.gap<=0)
    passed=(d.crosses==1)&(d.inside==1)&(d.cross_ms>0)&(d.zmin>0)
    d['passed']=100*passed
    d['safe']=100*(passed&(d.hit==0))
    for deadline in [2050,2100,2200,2500]:
        d['ontime'+str(deadline)]=100*(passed&(d.cross_ms<=deadline))
        d['success'+str(deadline)]=100*(passed&(d.hit==0)&(d.cross_ms<=deadline))
    d['risk10']=100*(d.gap<=10)
    d['maptype']=np.where(d.seed.map(m.set_index('seed').primary)>0,'primary','fallback')
    d['split']=np.select([d.seed<=7456,d.seed<=7576,d.seed<=7696],['main','shift','calibration'],default='validation')
    return d

def analyze(folder=None):
    m,r,d=read(False,folder)
    d=endpoints(m,d)
    out=[];comparisons=[];timing=[]
    metrics='hit passed safe ontime2100 success2100 gap bias cross_ms risk10 ontime2050 success2050 ontime2200 success2200 ontime2500 success2500'.split()
    for split,u in d.groupby('split'):
        tests=[('all','all',u)]+[(k,i,z) for k in ['C','event','maptype','profile'] for i,z in u.groupby(k)]
        for by,group,z in tests:
            for rule,y in z.groupby('rule'):
                out.append(dict(split=split,by=by,group=group,rule=rule,maps=y.seed.nunique(),n=len(y),
                  hits=(y.hit>0).sum(),on_time=(y.ontime2100>0).sum(),success=(y.success2100>0).sum(),
                  late=((y.passed>0)&(y.ontime2100==0)).sum(),miss=(y.passed==0).sum(),
                  p05=y.gap.quantile(.05),brakes=(y.id>=4).sum(),**y[metrics].mean().to_dict()))
        by_rule={rule:y.set_index(K).sort_index()[metrics] for rule,y in u.groupby('rule')}
        for rule,base in [('twice',b) for b in rules[:-1]]+[('once','center'),('once','tree')]:
            y,z=by_rule[rule],by_rule[base]
            comparisons.append(dict(split=split,rule=rule,base=base,
                avoided=(y.hit<z.hit).sum(),introduced=(y.hit>z.hit).sum(),
                gained=(y.success2100>z.success2100).sum(),lost=(y.success2100<z.success2100).sum(),
                **stats(y,z)))
        for rule,y in u.groupby('rule'):
            timing.append(dict(split=split,rule=rule,n=len(y),a_mm=y.a.abs().mean(),b_mm=y.b.abs().mean(),
                   **{k+'_'+str(q):y[k].quantile(q) for k in ['us1','us2'] for q in [.5,.99,1.]},
                   overruns=((y.us1>50000)|(y.us2>50000)).sum()))
    save(pd.DataFrame(out),'summary.csv')
    save(pd.DataFrame(comparisons),'contrasts.csv')
    save(pd.DataFrame(timing),'timing.csv')
    save(d[K+['profile','C','maptype','rule','split','a','b','ref0','ref1']+metrics],'endpoints.csv.gz')
if __name__=='__main__':analyze(sys.argv[1] if len(sys.argv)>1 else None)
