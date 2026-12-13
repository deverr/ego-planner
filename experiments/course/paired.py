"""Additional intervention: keep each full mission fixed except feedback delay."""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
import analyze
from analyze import outcomes,save
CONFIRM='--confirm' in sys.argv
if CONFIRM:sys.argv.remove('--confirm')
R=analyze.R=Path('results/confirm' if CONFIRM else 'results')
FIRST,LAST,LIMIT=(10001,10486,10324) if CONFIRM else (9001,9240,9160)
N=LAST-FIRST+1

EXTRAS=[0,50,100]
RULES=['minco','smooth','twice','smooth_twice']
def collect(file,folder):
    dest='matched_'+file+'.csv.gz'
    if folder:
        frames=[]
        for extra in EXTRAS:
            for part in 'ab':
                raw=pd.read_csv(Path(folder)/str(extra)/part/(file+'.csv'))
                if 'extra' in raw:assert raw.extra.eq(extra).all()
                frames.append(raw.assign(extra=extra))
        save(pd.concat(frames,ignore_index=True),dest)
    table=pd.read_csv(R/dest)
    assert not table.isna().any().any() and np.isfinite(table.select_dtypes('number')).all().all()
    return table

def validate(g,d,e):
    assert sorted(e.seed.unique())==list(range(FIRST,LAST+1))
    assert set(e.rule)==set(RULES) and set(e.extra)==set(EXTRAS)
    assert len(e)==12*N and e.done.eq(3).all() and e.ms.eq(12000).all()
    assert not e.duplicated(['seed','rule','extra']).any()
    assert g.groupby(['seed','stage']).size().eq(3).all() and len(g)==9*N
    assert len(g.drop(columns='extra').drop_duplicates())==3*N
    assert len(d)==36*N and d.duration.eq(4000).all() and (d.start==4000*d.stage).all()
    assert not d.duplicated(['seed','stage','extra','rule']).any()
    assert d['join'].max()<1e-6 and e.violation.eq(0).all()
    assert e.groupby('seed').profile.nunique().max()==1
    assert e[e.rule.isin(['smooth','minco'])].groupby(['seed','rule'])[['ref0','ref1','ref2']].nunique().max().max()==1
    assert d[d.rule=='twice'].groupby(['seed','stage']).fallback.nunique().max()==1
    table={}
    for line in open(R/'matched.csv'):
        key,profile,base,*tail=line.split(',')
        assert int(base)==0 and len(tail)==4400
        table[int(key)]=(profile,np.array(tail,int))
    for row in e.itertuples():assert row.profile==table[row.seed][0]
    for row in d.itertuples():
        arr=table[row.seed][1]
        assert row.delivered==np.searchsorted(arr,row.start+3995-row.extra,side='right')
        if row.rule in ['twice','smooth_twice']:
            for j,age in [(1450,row.age1),(1700,row.age2)]:
                t=row.start+j
                assert age==t-5*(np.searchsorted(arr,t-row.extra,side='right')-1)

def bootstrap(d):
    rng=np.random.default_rng(8834+len(d))
    w=np.zeros((10000,len(d)))
    for idx in d.groupby(['split','profile']).indices.values():
        n=len(idx)
        w[:,idx]=rng.multinomial(n,np.full(n,1/n),10000)
    return w/len(d)

def main(folder=None):
    g,d,e,t=[collect(k,folder) for k in ['gates','decisions','episodes','trace']]
    validate(g,d,e)
    x=outcomes(e)
    x['split']=np.where(x.seed<=LIMIT,'main','shift')
    x['loss_mm']=x.ref_mm-x.gap_mm
    x['success_pp']=100.*x.safe
    x['contact_pp']=100.*x.contact
    x['worst_loss_mm']=1000*np.max([x[f'ref{k}']-x[f'gap{k}'] for k in range(3)],axis=0)
    save(x,'matched_missions.csv.gz')
    rows=[];effects=[]
    metrics=['success_pp','contact_pp','gap_mm','ref_mm','loss_mm','worst_loss_mm']
    for name,block in [('all',x),*x.groupby('split')]:
        maps=block[['seed','split','profile']].drop_duplicates().sort_values('seed')
        w=bootstrap(maps)
        def contrast(A,B,test,rule,condition):
            assert A.index.equals(B.index) and A.index.equals(pd.Index(maps.seed))
            delta=(A-B).to_numpy()
            lo,hi=np.quantile(w@delta,[.025,.975],axis=0)
            row=dict(split=name,test=test,rule=rule,extra=condition,maps=len(A))
            for j,col in enumerate(metrics):
                row.update({col:delta[:,j].mean(),col+'_lo':lo[j],col+'_hi':hi[j]})
            effects.append(row)
        sets={}
        for (rule,extra),sub in block.groupby(['rule','extra']):
            sets[rule,extra]=sub.set_index('seed').sort_index()[metrics]
            rows.append(dict(split=name,rule=rule,extra=extra,maps=len(sub),safe=sub.safe.sum(),
                      hits=sub.contact.sum(),p05_mm=sub.gap_mm.quantile(.05),**sub[metrics].mean().to_dict()))
        for rule in RULES:
            sets[rule,'mean']=sum(sets[rule,i] for i in EXTRAS)/3
            for i in EXTRAS[1:]:
                contrast(sets[rule,i],sets[rule,0],'vs_0ms',rule,i)
        for rule,base in [('smooth_twice','smooth'),('smooth_twice','twice'),('smooth_twice','minco'),('twice','minco')]:
            for i in [*EXTRAS,'mean']:
                contrast(sets[rule,i],sets[base,i],'vs_'+base,rule,i)
            contrast(sets[rule,100]-sets[rule,0],sets[base,100]-sets[base,0],'interaction_'+base,rule,100)
    save(pd.DataFrame(rows),'matched_summary.csv')
    save(pd.DataFrame(effects),'matched_effects.csv')
    print('paired',len(e),'missions',len(d),'plans',len(t),'trace samples')
if __name__=='__main__':main(sys.argv[1] if len(sys.argv)>1 else None)
