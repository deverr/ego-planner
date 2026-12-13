"""Paired changes across control delays and predictor-by-delay interaction."""
import numpy as np
import pandas as pd
from data import R,save
def main():
    rows=[]
    for tag,name in [('step','horizon'),('ramp','ramp_samples')]:
        y=pd.read_csv(R/(name+'.csv.gz'))
        y['actual']=1000*y[['actual0','actual1']].min(axis=1)
        y['hit_pp']=100*(y.actual<=0)
        y['rmse']*=1000
        z=y.groupby(['variant','C','seed'])[['actual','hit_pp','rmse','cross_ms']].mean()
        n=y.seed.nunique()
        rng=np.random.default_rng(65016620 if tag=="ramp" else 44552+n)
        weights=np.empty((10000,n))
        for i in [0,1]:
            weights[:,i::2]=rng.multinomial(n//2,np.ones(n//2)/(n//2),10000)/n
        def add(c,what,d):
            assert d.index.is_monotonic_increasing and len(d)==n and not d.isna().any().any()
            lo,hi=np.quantile(weights@d.to_numpy(),[.025,.975],axis=0)
            rows.append(dict(test=tag,C=c,comparison=what,**{
                k+s:x for j,k in enumerate(d.columns) for s,x in
                [('',d[k].mean()),('_lo',lo[j]),('_hi',hi[j])]}))
        for c in [50,100]:
            orig=z.loc['original',c,:]-z.loc['original',0,:]
            quad=z.loc['quadratic',c,:]-z.loc['quadratic',0,:]
            add(c,'original_vs_zero',orig)
            add(c,'quadratic_vs_zero',quad)
            add(c,'difference_in_differences',quad-orig)
            add(c,'quadratic_vs_coast',z.loc['quadratic',c,:]-z.loc['coast',c,:])
    save(pd.DataFrame(rows),'control_contrasts.csv')
if __name__=='__main__':main()
