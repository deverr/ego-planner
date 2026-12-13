"""Descriptive map-level tail of the clearance loss at a fixed reference."""
from data import R,save
import numpy as np
import pandas as pd

def main():
    rows=[]
    for tag,prefix,file in [('step','','horizon'),('ramp','ramp_','ramp_samples')]:
        r=pd.read_csv(R/(prefix+'routes.csv.gz'))
        d=pd.read_csv(R/(file+'.csv.gz'))
        g=r.groupby(['seed','action']).gap.min().groupby(level=0).max()
        d['loss']=1000*(d.seed.map(g)-d[['actual0','actual1']].min(axis=1))
        assert d.groupby(['C','variant','seed']).size().eq(6).all()
        n=d.seed.nunique()
        rng=np.random.default_rng(43821+n)
        i=np.column_stack([2*rng.integers(0,n//2,(10000,n//2))+offset for offset in [0,1]])
        for (c,rule),z in d.groupby(['C','variant']):
            a=z.groupby('seed').loss.max().to_numpy()
            assert len(a)==n and np.isfinite(a).all()
            lo,hi=np.quantile(np.quantile(a[i],.9,axis=1),[.025,.975])
            rows.append(dict(sample=tag,C=c,rule=rule,maps=n,median=np.median(a),
                             p90=np.quantile(a,.90),lo=lo,hi=hi,p95=np.quantile(a,.95)))
    save(pd.DataFrame(rows),'loss_tail.csv')
if __name__=='__main__':main()
