"""Synchronous odometry samples, integer FIFO release times in ms."""
from pathlib import Path
import numpy as np
with Path('results/delays.csv').open('w') as f:
    f.write('seed,profile,source,start,'+','.join('r%d'%i for i in range(800))+'\n')
    for seed in [*range(6001,6401),*range(6501,6621)]:
        t=np.arange(800)*5
        rng=np.random.default_rng(541000+seed)
        phase=rng.uniform(0,2*np.pi)
        slow=57+42*np.sin(2*np.pi*t/rng.uniform(3600,6500)+phase)+rng.uniform(-4,4,len(t))
        burst=rng.uniform(14,28,len(t))
        for a in rng.integers(0,3850,6):
            burst[(t>=a)&(t<a+rng.integers(120,440))]+=rng.uniform(68,106)
        prof=dict(slow=slow,burst=np.minimum(burst,158))
        for k,req in prof.items():
            if k!=("slow" if seed%2 else "burst"):continue
            release=np.maximum.accumulate(np.ceil((t+req)/5).astype(int)*5)
            f.write(f'{seed},{k},synthetic,0,'+','.join(map(str,release))+'\n')
