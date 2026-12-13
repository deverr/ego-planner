"""Compare the live C++ decisions and states to independent counterfactual rolls."""
from model import *
import hashlib

def verify_schedules():
    releases=pd.read_csv(R/'delays.csv')
    ts=np.arange(800)*5
    both=pd.concat([pd.read_csv(R/(n+'.csv.gz')) for n in ('train','test','rescue')])
    ages=both.drop_duplicates(['seed','profile']).set_index(['seed','profile'])
    assert both.groupby(['seed','profile'])[['age','mean','recent','frac']].nunique().max().max()==1
    assert not releases.duplicated(['seed','profile']).any()
    assert len(releases)==2100
    for r in releases.itertuples(index=False,name=None):
        t=np.array(r[4:])
        assert np.all(np.diff(t)>=0) and np.all(t>=ts)
        key=r[:2]
        if key not in ages.index:continue
        ix=t.searchsorted(ts[:251],side='right')-1
        a=ts[:251][ix>=0]-ts[ix[ix>=0]]
        f=ages.loc[key]
        assert np.allclose([a[-1],a.mean(),a[-40:].mean(),(a[-40:]>120).mean()],
                           [f.age,f['mean'],f.recent,f.frac],atol=1e-9,rtol=0)

def verify_live(folder,stage='test'):
    prefix='' if stage=='test' else 'rescue_'
    if folder:
        def read(name):
            return pd.concat([pd.read_csv(Path(folder)/p/(name+'.csv')) for p in 'ab'],ignore_index=True)
        online=read('live')
        flown=read('samples')
        grids=read('maps')
        save(online,prefix+'live.csv')
        save(flown,prefix+'live_samples.csv.gz')
        save(grids,prefix+'live_maps.csv')
    else:
        online=pd.read_csv(R/(prefix+'live.csv'))
        flown=pd.read_csv(R/(prefix+'live_samples.csv.gz'))
        grids=pd.read_csv(R/(prefix+'live_maps.csv'))
    test=pd.read_csv(R/(stage+'.csv.gz'))
    ref=pd.read_csv(R/(prefix+'choices.csv.gz'))
    ref=ref[(ref.rule=='full')&(ref.budget==0)&ref.fly]
    assert not online.duplicated(K).any() and len(flown)==2*len(online)
    maps=pd.read_csv(R/(stage+'_maps.csv'))
    assert grids.seed.tolist()==maps.seed.tolist()
    cmp=online.merge(ref,on=K,how='outer',indicator=True,suffixes=('_live','_py'),validate='1:1')
    same=cmp._merge.eq('both')
    score_diff=abs(cmp.score_live-cmp.score_py)
    selected=flown.merge(test,on=A+['side'],how='left',suffixes=('_live','_ref'),validate='1:1')
    cols=['actual','gap','age','ex','ey','cross_ms','fork_x','fork_y']
    diag={c:abs(selected[c+'_live']-selected[c+'_ref']).max() for c in cols}
    print('tasks',len(cmp),'common',same.sum(),'choice mismatches',
          (same&(cmp.action_live!=cmp.action_py)).sum(),'max score difference',score_diff.max())
    print('state audit',diag)
    print('CPU wall time us',online.us.quantile([.5,.95,.99]).to_dict())
    assert grids.equals(maps)
    assert same.all() and cmp.action_live.eq(cmp.action_py).all() and score_diff.max()<1.e-9
    assert not selected.isna().any().any() and max(diag.values())<1.e-9
    assert flown[A].drop_duplicates().reset_index(drop=True).equals(online[A])
    stats={'tasks':len(cmp),'max_score_difference_m':score_diff.max(),'max_state_differences':diag,
           'selection_us':{str(p):online.us.quantile(p) for p in [.5,.95,.99]},
           'model_sha256':hashlib.sha256((R/'models.json').read_bytes()).hexdigest()}
    (R/(prefix+'audit.json')).write_text(json.dumps(stats,indent=2,default=float)+'\n')

if __name__=='__main__':
    verify_live(sys.argv[1] if len(sys.argv)>1 else None)
    verify_live(sys.argv[2] if len(sys.argv)>2 else None,"rescue")
    verify_schedules()
    print('Release schedules and decision-time age features verified')
