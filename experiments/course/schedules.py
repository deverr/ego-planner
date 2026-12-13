"""Replay observed end-to-end delivery times on the 5 ms control clock."""
import numpy as np
import pandas as pd
from pathlib import Path
import sys
confirm='--confirm' in sys.argv
if confirm:sys.argv.remove('--confirm')
R=Path('results/confirm' if confirm else 'results')
R.mkdir(exist_ok=True,parents=True)
if len(sys.argv)>1:
    d=pd.read_csv(sys.argv[1])
    d.to_csv(R/'transport_raw.csv.gz',index=False,compression={'method':'gzip','mtime':0})
else:d=pd.read_csv(R/'transport_raw.csv.gz')
assert d.groupby('profile').size().eq(4600).all()
logs=[];delay={}
for name,g in d.groupby('profile'):
    assert np.array_equal(g['index'],np.arange(4600))
    assert np.all(np.diff(g.received_ns)>=0) and (g.received_ns>=g.sent_ns).all()
    delay[name]=(g.received_ns-g.source_ns).to_numpy()*1e-6
    for what,dt in [('full',delay[name]),('after_send',(g.received_ns-g.sent_ns).to_numpy()*1e-6)]:
        logs.append(dict(profile=name,metric=what,n=len(dt),mean=dt.mean(),median=np.median(dt),
            p99=np.quantile(dt,.99),maximum=dt.max()))
pd.DataFrame(logs).to_csv(R/'transport.csv',index=False)
from contextlib import nullcontext
bank=range(10001,10487) if confirm else list(range(8101,8461))+list(range(9001,9241))
with (nullcontext() if confirm else (R/'schedule.csv').open('w')) as f, (R/'matched.csv').open('w') as test:
    for seed in bank:
        # Rotate traces, preserving source order by FIFO at the wrap-around.
        name=['direct','slow','burst'][(seed-8101)%3]
        extra=((seed-8101)//3%3)*50 if seed<9001 else 0
        i=np.arange(4400)
        offset=int(np.random.default_rng(5805+seed).integers(0,4600))
        t=delay[name][(i+offset)%4600]
        releases=np.maximum.accumulate(5*i+np.ceil(t/5).astype(int)*5+extra*(i>=120))
        age=i*5-5*(np.searchsorted(releases,i*5,side='right')-1)
        assert age.max()+(100 if seed>=9001 else 0)<=260,(seed,age.max())
        (f if seed<9001 else test).write(f'{seed},{name},{extra},'+','.join(map(str,releases))+'\n')
