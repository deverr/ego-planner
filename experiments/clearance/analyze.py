import json
from pathlib import Path
import pandas as pd
import numpy as np
from margin import DELAY,RULES,fit,margin

out=Path(__file__).resolve().parent/'results'
def save(rows,name):
    pd.DataFrame(rows).to_csv(out/(name+'.csv'),index=False,float_format='%.8g')

def load(name,lo,hi):
    x=pd.read_csv(out/(name+'.csv'))
    assert set(x.seed)==set(range(lo,hi+1)) and len(x)==24*(hi-lo+1)
    assert set(x.profile)==set(DELAY) and set(x.arm)=={'raw','kf10'} and set(x.side)=={0,1}
    assert not x.duplicated(['seed','arm','profile','side']).any()
    assert np.isfinite(x.select_dtypes('number')).all().all()
    assert x.plan.min()>.73 and (x.zmin>0).all()
    assert x.groupby(['seed','side']).plan.nunique().max()==1
    assert x.groupby(['seed','profile']).age_ms.nunique().max()==1
    for k,ms in DELAY.items():
        if k!='fifo50': assert np.allclose(x[x.profile==k].age_ms, ms + (5*400/801 if ms else 0))
    x['loss']=x.plan-x.actual
    return x

def ci(x,rng):
    x=np.asarray(x)
    idx=rng.integers(0,len(x),(10000,len(x)))
    return np.quantile(x[idx].mean(axis=1),[.025,.975])

def effects(x,batch):
    # max within each paired side set before differencing by delay
    rng=np.random.default_rng(7183)
    summary=[]
    sweep=[]
    for arm,a in x.groupby('arm'):
        a=a.sort_values(['seed','side'])
        zero=a[a.profile=='zero']
        L0=zero.loss.to_numpy()
        W0=L0.reshape(-1,2).max(axis=1)
        for profile in DELAY:
            d=a[a.profile==profile]
            L=d.loss.to_numpy()
            W=L.reshape(-1,2).max(axis=1)
            delta=W-W0
            low,high=ci(delta,rng)
            shifts=(L-L0).reshape(-1,2)
            summary.append(dict(batch=batch,arm=arm,profile=profile,seeds=len(W),
                mean_age_ms=d.age_ms.mean(),rmse_cm=d.rmse.mean()*100,
                tangent_abs_cm=d.tangent.abs().mean()*100,normal_abs_cm=d.normal.abs().mean()*100,
                mean_worst_cm=W.mean()*100,p95_worst_cm=np.quantile(W,.95)*100,
                delta_mean_cm=delta.mean()*100,ci_low_cm=low*100,ci_high_cm=high*100,
                p95_delta_cm=np.quantile(delta,.95)*100,
                one_side_worse_pct=100*np.mean(L>L0),one_side_better_pct=100*np.mean(L<L0),
                opposite_pct=100*np.mean(shifts[:,0]*shifts[:,1]<0),
                worse_1cm_pct=100*np.mean(delta>.01),better_1cm_pct=100*np.mean(delta<-.01),
                normal_mae_cm=100*np.mean(np.abs(d.normal-L)),
                guard10_fail_pct=100*np.mean(W>=.1),guard10_new_pct=100*np.mean((W>=.1)&(W0<.1)),
                guard10_recover_pct=100*np.mean((W<.1)&(W0>=.1))))
            for mm in (20,50,100,150,200,250,300,350,400):
                b=mm*.001
                # Pick a radius to give the commanded path exactly this spare
                # distance. For each side/seed that radius is fixed across arms.
                assert (d.plan-.33-b>0).all()
                sweep.append(dict(batch=batch,arm=arm,profile=profile,buffer_mm=mm,
                    side_fail_pct=100*np.mean(L>=b),either_fail_pct=100*np.mean(W>=b),
                    new_pct=100*np.mean((W>=b)&(W0<b)),recovered_pct=100*np.mean((W<b)&(W0>=b))))
    return summary,sweep

def evaluate(d,m,batch,arm):
    b=margin(m,d)
    miss=(d.loss>b+1.e-12)
    # Uniform nominal buffer across [0,40] cm. Integrate over the radius
    # range analytically, without treating obstacle widths as extra trials.
    accept=np.maximum(0,.4-b)/.4
    unsafe=np.maximum(0,np.minimum(.4,d.loss)-b)/.4
    return dict(batch=batch,arm=arm,rule=m['rule'],seeds=d.seed.nunique(),
        offset_cm=100*m['offset'],mean_cm=100*b.mean(),p95_cm=100*np.quantile(b,.95),
        joint_cov_pct=100*(1.-miss.groupby(d.seed).max().mean()),
        local_cov_pct=100*(1.-miss.mean()),accept_pct=100*accept.mean(),
        false_accept_pct=100*unsafe.mean(),unsafe_given_accept_pct=100*unsafe.sum()/max(accept.sum(),1e-12),
        pass10_pct=100*(b<.1).mean(),unsafe10_pct=100*((b<.1)&(d.loss>=.1)).mean())

if __name__=='__main__':
    main=load('paired',1,400)
    test=main[main.seed>300]
    no=load('no_ka',301,400)
    mixed=load('mixed',401,500)
    assert np.allclose(test.plan,no.plan)
    eff=[]; sweep=[]; policies=[]; forecasts=[]; models={}
    batches={'test':test,'mixed':mixed,'no_ka':no}
    for label,d in {'all':main,**batches}.items():
        s,w=effects(d,label)
        eff+=s; sweep+=w
    for arm,a in main.groupby('arm'):
        tr=a[a.seed<=200]
        cal=a[(a.seed>200)&(a.seed<=300)]
        models[arm]={rule:fit(rule,tr,cal) for rule in RULES}
        for label,b in batches.items():
            d=b[b.arm==arm]
            saved=d[['seed','arm','profile','side','loss']].copy()
            saved['batch']=label
            for rule,m in models[arm].items():
                policies.append(evaluate(d,m,label,arm))
                saved[rule]=margin(m,d)
            forecasts.append(saved)
    save(eff,'effects'); save(sweep,'sweep'); save(policies,'policies')
    save(pd.concat(forecasts),'forecasts')
    (out/'models.json').write_text(json.dumps(models,indent=2,allow_nan=False)+'\n')
