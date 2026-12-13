import json
from dataset import *

def check(folder=None,third=False):
    prefix='third_' if third else ''
    if folder:
        def join(name):
            return pd.concat([pd.read_csv(Path(folder)/i/(name+'.csv')) for i in 'ab'],ignore_index=True)
        live=join('decisions')
        actual=join('samples')
        maps=join('maps')
        outcome=actual[AK+['actual0','actual1','cross_ms','fork_x','fork_y']]
        assert live[AK].equals(outcome[AK])
        live=live.merge(outcome,on=AK,validate='1:1')
        ref=pd.read_csv(R/(prefix+'maps.csv'))
        pd.testing.assert_frame_equal(maps,ref[ref.seed>=5181].reset_index(drop=True))
        save(live,prefix+'live.csv.gz')
    else:live=pd.read_csv(R/(prefix+'live.csv.gz'))
    choices=pd.read_csv(R/(prefix+'choices.csv.gz'))
    method='tree1450' if third else 't1450'
    expected=choices[choices.rule==method]
    cmp=live.merge(expected,on=K,how='outer',suffixes=('','_py'),validate='1:1')
    assert not cmp.isna().any().any()
    assert cmp.action.eq(cmp.action_py).all()
    error=abs(cmp.score-cmp.score_py).max()
    assert error<1e-9
    ref=pd.read_csv(R/(prefix+'flights.csv.gz'))
    z=live.merge(ref,on=AK,suffixes=('','_ref'),validate='1:1')
    assert len(z)==len(live)
    diffs={k:float(abs(z[k]-z[k+'_ref']).max()) for k in ['actual0','actual1','cross_ms','fork_x','fork_y']}
    assert max(diffs.values())<1e-8
    stats=dict(rule=method,n=len(live),score_diff=error,physical_differences=diffs,
               us={str(p):float(live.us.quantile(p)) for p in [.5,.95,.99,1.]},over50ms=int((live.us>50000).sum()))
    (R/(prefix+'audit.json')).write_text(json.dumps(stats,indent=2)+'\n')
    print(stats)
if __name__=='__main__':
    third='--third' in sys.argv
    if third:sys.argv.remove('--third')
    check(sys.argv[1] if len(sys.argv)>1 else None,third)
