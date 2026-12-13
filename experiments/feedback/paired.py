"""Secondary diagnostic. Hold the reference and noise fixed and remove delay."""
from analyze import R,save
import pandas as pd
import numpy as np
s=pd.read_csv(R/'samples.csv.gz')
s=s[(s.seed>1750)&(s.action==0)&s.profile.isin(['slow','burst','zero','relay','tail'])].copy()
s['projected_gap']=s.gap-s.err_proj
s['norm_gap']=s.gap-s.err_norm
g=s.groupby(['seed','arm','profile'])
w=g[['gap','actual','projected_gap','norm_gap']].min()
w['through']=g.ny.prod()<0
w['crossed_inside']=g.inside.first()
z=w.xs('zero',level=2)
d=w.reset_index().query("profile!='zero'").join(z.add_prefix('base_'),on=['seed','arm'])
assert np.allclose(d.gap,d.base_gap)
for k in ('actual','projected_gap','norm_gap'):
    d[k+'_delta_mm']=1000*(d['base_'+k]-d[k])
d['loss_mm']=1000*(d.gap-d.actual)
d['touch']=d.actual<=0
save(d,'paired.csv')
f=d[d.through]
out=f.groupby(['arm','profile']).agg(n=('seed','size'),mean_delta_mm=('actual_delta_mm','mean'),
    p95_delta_mm=('actual_delta_mm',lambda x:x.quantile(.95)),
    p95_loss_mm=('loss_mm',lambda x:x.quantile(.95)),max_loss_mm=('loss_mm','max'),
    worse=('actual_delta_mm',lambda x:(x>0).sum()),touch=('touch','sum'))
save(out.reset_index(),'through.csv')
print(out.to_string())
print(d[d['touch']][['seed','arm','profile','gap','actual','actual_delta_mm','through']].round(5).to_string(index=False))
