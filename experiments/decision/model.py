"""Candidate score functions, with explicit input whitelist."""
import json
import os
from dataset import *

def features(d,t,rule):
    base={k:d[k].to_numpy() for k in ['speed','time','gap','nx','ny']}
    nx,ny=base['nx'],base['ny']
    for j in range(5):
        a,b=d[f'ax{j}'].to_numpy(),d[f'ay{j}'].to_numpy()
        base[f'p{j}']=nx*a+ny*b
        base[f'q{j}']=nx*a*abs(a)+ny*b*abs(b)
    x=base.copy()
    if rule=='geo':return x
    def observed(k):return d[k+str(t)].to_numpy()
    ages={} if rule=='no_clock' else {k:observed(k) for k in ['mean','age','recent','frac']}
    for k,a in ages.items():
        x[k]=a
        for n,b in base.items():x[k+'*'+n]=a*b
    obs={k:nx*observed(k+'x')+ny*observed(k+'y') for k in ['e','ev','m','mv']}
    if rule not in ['frozen','state']:
        for k in OBS[12:]:obs[k]=ny*observed(k)
    for k,v in obs.items():
        x[k]=v
        for n,a in ages.items():x[n+'*'+k]=a*v
        if rule!='frozen':
            x[k+'*time']=v*base['time']
            x[k+'*speed']=v*base['speed']
    return x

def fit(x,y):
    mu,sd=x.mean(0),x.std(0).clip(1e-10)
    z=(x-mu)/sd
    w=np.linalg.solve(z.T@z+5*np.eye(x.shape[1]),z.T@(y-y.mean()))/sd
    return dict(w=w.tolist(),b=float(y.mean()-mu@w))

def predict(x,model):
    return x@model['w']+model['b']

def estimate(r,o,d):
    f=d.merge(r,on=['seed','action']).merge(o,on=K)
    f=f.sort_values(AK+['side']).reset_index(drop=True)
    train=f.seed.isin(SPLITS['train']).to_numpy()
    loss=(f.gap-np.where(f.side==0,f.actual0,f.actual1)).to_numpy()
    responses=f[AK+['side','gap']].assign(loss=loss)
    frozen=json.loads((R/'models.json').read_text())['kf10']['full']
    models={}
    for rule,t in [('geo',1500),('state',1500),('no_clock',1500),('frozen',1250)]+[('full',t) for t in T]:
        feat=features(f,t,rule)
        x=np.column_stack(list(feat.values()))
        if rule=='frozen':
            assert list(feat)==frozen['columns']
            y=(x-frozen['mu'])/frozen['sd']@frozen['weights']+frozen['intercept']
            responses[rule]=y
            continue
        name=rule if rule!='full' else 't'+str(t)
        model=fit(x[train],loss[train])
        models[name]=dict(columns=list(feat),**model)
        responses[name]=predict(x,model)
        if rule=='full' and t in (1250,1500):
            from sklearn.ensemble import HistGradientBoostingRegressor
            est=HistGradientBoostingRegressor(max_iter=140,max_leaf_nodes=15,learning_rate=.08,
                                             early_stopping=False,random_state=181)
            est.fit(x[train],loss[train])
            responses['tree'+str(t)]=est.predict(x)
    # Reuse the late policy on older inputs. Same dimensions, no refit.
    for t in T[:-1]:
        feat=features(f,t,'full')
        assert list(feat)==models['t1500']['columns']
        responses['mask'+str(t)]=predict(np.column_stack(list(feat.values())),models['t1500'])
    (R/'coefficients.json').write_text(json.dumps(models,indent=1,allow_nan=False)+'\n')
    scores=responses[AK].drop_duplicates().reset_index(drop=True)
    gap=responses.gap.to_numpy()
    scores['clear']=gap.reshape(-1,2).min(1)
    for k in responses.columns[7:]:
        scores[k]=(gap-responses[k].to_numpy()).reshape(-1,2).min(1)
    save(responses[~train],'predictions.csv.gz')
    return scores

def choose(scores,d):
    methods=list(scores.columns[len(AK):])
    branch=scores.merge(d,on=AK,validate='1:1')
    branch['actual']=branch[['actual0','actual1']].min(axis=1)
    branch['touch']=branch.actual<=0
    branch['oracle']=branch.actual
    rows=[]
    for m in methods+['oracle']:
        z=branch[branch[m]>=branch.groupby(K)[m].transform('max')-1.e-9].sort_values('action')
        z=z.drop_duplicates(K).sort_values(K)
        rows.append(z[K+['action','actual','touch','cross_ms']].assign(rule=m,score=z[m]))
    q=pd.concat(rows,ignore_index=True)
    return branch,q

if __name__=='__main__':
    maps,r,o,d=read()
    b,chosen=choose(estimate(r,o,d),d)
    save(chosen[chosen.seed>5180],'choices.csv.gz')
    save(b[b.seed>5180],'branches.csv.gz')
    print('Locked decisions for',chosen.rule.unique())
