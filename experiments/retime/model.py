"""Linear directional-loss models. One row per reference pillar."""
from pathlib import Path
import numpy as np
import pandas as pd
import json
import sys

R=Path('results')
names=['geometry','history','recent','history_state','full']
arms=['raw','kf10']
K=['seed','arm','profile']
A=K+['action']
def save(d,name):
    d.to_csv(R/name,index=False,float_format='%.13g',
             compression=dict(method='gzip',mtime=0) if name.endswith('gz') else None)

def features(s,method):
    # Only reference and already delivered measurements can enter this function.
    x={k:s[k] for k in ('speed','time','gap','nx','ny')}
    def project(a,b): return a*s.nx+b*s.ny
    for j in range(5):
        ax,ay=s[f'ax{j}'],s[f'ay{j}']
        x[f'p{j}']=project(ax,ay)
        x[f'q{j}']=project(ax*abs(ax),ay*abs(ay))
    ages=[] if method=='geometry' else ['mean']
    if method in ('full','recent'): ages+=['age','recent','frac']
    base=list(x)
    for a in ages:
        x[a]=s[a]
        for k in base: x[a+'*'+k]=s[a]*x[k]
    if method in ('history_state','full'):
        for k in ['e','ev','m','mv']:
            h=project(s[k+'x'],s[k+'y'])
            x[k]=h
            for a in ages:x[a+'*'+k]=s[a]*h
    return pd.DataFrame(x)

def inputs(stage,folder=None):
    train=stage=='train'
    first,last=(3001,3300) if train else (3701,3900) if stage=='rescue' else (3301,3600)
    if folder:
        def read(k):
            return pd.concat([pd.read_csv(Path(folder)/p/(k+'.csv')) for p in 'ab'],ignore_index=True)
        maps,s=read('maps'),read('samples')
    else:
        maps=pd.read_csv(R/(stage+'_maps.csv'))
        s=pd.read_csv(R/(stage+'.csv.gz'))
    assert maps.seed.tolist()==list(range(first,last+1))
    assert not s.duplicated(A+['side']).any() and not s.isna().any().any()
    assert set(s.side)=={0,1} and s.groupby(A).size().eq(2).all()
    assert s.action.between(0,6).all()
    assert s.prefix_gap.min()>0 and s.min_ms.min()>1250 and s.zmin.min()>0
    assert s.gap.min()>=.001 and s.crosses.eq(1).all() and s.cross_ms.min()>1250
    assert s.groupby(['seed','action','side'])[['gap','time','nx','ny','speed','plane_v']].nunique().max().max()==1
    obs='age mean recent frac ex ey evx evy mx my mvx mvy fork_x fork_y prefix_gap'.split()
    assert s.groupby(K)[obs].nunique().max().max()==1
    profiles=['slow','burst'] if train else ['slow','burst','wind']
    idx=pd.MultiIndex.from_product([maps.seed,arms,profiles],names=K)
    counts=s.groupby(K).size().reindex(idx,fill_value=0)
    assert np.array_equal(counts,np.repeat(2*maps.branches,2*len(profiles)))
    assert maps.branches.sum()==s.groupby('seed').action.nunique().sum()
    if folder:
        save(maps,stage+'_maps.csv')
        save(s,stage+'.csv.gz')
    print(stage,'maps',len(maps),'branches',maps.branches.value_counts().sort_index().to_dict(),
          'flights',len(s)//2,'profiles',profiles)
    return maps,s

def fit(d,name):
    x=features(d,name)
    y=(d.gap-d.actual).to_numpy()
    mu=x.to_numpy().mean(0)
    sd=x.to_numpy().std(0).clip(1e-10)
    z=(x.to_numpy()-mu)/sd
    w=np.linalg.solve(z.T@z+5*np.eye(z.shape[1]),z.T@(y-y.mean()))
    return dict(columns=list(x),mu=mu.tolist(),sd=sd.tolist(),weights=w.tolist(),intercept=y.mean())

def predict(d,name,model):
    x=features(d,name)
    assert list(x)==model['columns']
    return (x.to_numpy()-model['mu'])/model['sd'] @ model['weights']+model['intercept']

def export(models):
    Path('build').mkdir(exist_ok=True)
    with open('build/coeff.inc','w') as f:
        for arm,bank in models.items():
            p=bank['full']
            w=np.array(p['weights'])/p['sd']
            b=p['intercept']-w@p['mu']
            f.write('if(arm=="%s"){\n'%arm)
            f.write('constexpr double w[]={'+','.join(format(x,'.17g') for x in w)+'};\n')
            f.write('if(i!=sizeof(w)/sizeof(w[0]))throw std::logic_error("feature count");\n')
            f.write('return std::inner_product(x,x+i,w,%.17g);}\n'%b)

if __name__=='__main__':
    maps,d=inputs('train',sys.argv[1] if len(sys.argv)>1 else None)
    models={a:{k:fit(d[d.arm==a],k) for k in names} for a in arms}
    (R/'models.json').write_text(json.dumps(models,indent=2,allow_nan=False)+'\n')
    export(models)
