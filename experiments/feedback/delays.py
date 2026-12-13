"""Prepare causal FIFO release schedules. Original ROS logs are optional after export."""
from pathlib import Path
import numpy as np
import sys,hashlib,json
root=Path(__file__).resolve().parent
traces=Path(sys.argv[1])
groups={'relay':['s1_d50_raw','s1_d50_kf10','s1_d50_kf10+lp','s1_d50_cv','s1_d50_multi+lp','s2_d50_raw','s2_d50_kf10','s2_d50_kf10+lp'],
        'tail':['s1_d50_multi','s2_d50_cv','s2_d50_multi','s2_d50_multi+lp']}
log={}
bank={}
for files in groups.values():
    for name in files:
        path=traces/name/'relay.csv'
        t,s=np.loadtxt(path,delimiter=',',skiprows=1).T
        assert np.min(t-s)>=0
        log[name]=hashlib.sha256(path.read_bytes()).hexdigest()
        bank[name]=1000*(t-s)
narrow='--narrow' in sys.argv
confirm='--confirm' in sys.argv
with (root/'results'/('confirm_delays.csv' if confirm else 'narrow_delays.csv' if narrow else 'delays.csv')).open('w') as out:
    out.write('seed,profile,source,start,'+','.join('r%d'%i for i in range(800))+'\n')
    for seed in (range(2301,2501) if confirm else range(2001,2201) if narrow else range(1301,1901)):
        t=np.arange(800)*5
        rng=np.random.default_rng(541000+seed)
        phase=rng.uniform(0,2*np.pi)
        slow=57+42*np.sin(2*np.pi*t/rng.uniform(3600,6500)+phase)+rng.uniform(-4,4,len(t))
        burst=rng.uniform(14,28,len(t))
        for a in rng.integers(0,3850,6):
            burst[(t>=a)&(t<a+rng.integers(120,440))]+=rng.uniform(68,106)
        delays=dict(slow=slow,burst=np.minimum(burst,158))
        if seed>1750 and not confirm:delays.update(wind=slow,zero=np.zeros_like(t))
        if narrow:delays['d80']=np.full_like(t,80)
        for prof in list(delays)+([] if confirm else ['tail'] if narrow else list(groups) if seed>1750 else []):
            name='synthetic';i=0
            if prof in groups:
                name=groups[prof][(seed-1751)%len(groups[prof])]
                i=int(rng.integers(0,len(bank[name])-800))
                req=bank[name][i:i+800]
            else:req=delays[prof]
            # replay per-message durations on fixed 200 Hz timestamps
            release=np.maximum.accumulate(np.ceil((t+req)/5).astype(int)*5)
            assert np.all(release>=t)
            out.write(f'{seed},{prof},{name},{i},'+','.join(map(str,release))+'\n')
(root/'results/sources.json').write_text(json.dumps(log,indent=2)+'\n')
