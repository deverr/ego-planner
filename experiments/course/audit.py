"""Cross-check 1 kHz simulator geometry from sparse 100 Hz positions."""
from pathlib import Path
import pandas as pd
import numpy as np
from score_trace import gaps

def audit(root,prefix):
    def read(file):return pd.read_csv(root/(prefix+file+'.csv.gz'))
    keys=['seed','rule']+(['extra'] if prefix else [])
    g=read('gates')
    e=read('episodes').set_index(keys)
    t=read('trace')
    assert set(t.groupby(keys).groups)==set(e[(e.index.get_level_values('seed')%30==1)&(e.ms>0)].index)
    rows=[]
    for key,z in t.groupby(keys):
        row=e.loc[key]
        assert np.array_equal(z.ms,np.arange(0,row.ms,10))
        assert z.x.iloc[0]==z.y.iloc[0]==0
        if row.done!=3:continue
        geo=g[g.seed==key[0]].drop_duplicates('stage').sort_values('stage')
        posts=pd.DataFrame([((2+4*r.stage)*r.speed,y,radius) for r in geo.itertuples()
              for y,radius in [(r.y0,r.r0),(r.y1,r.r1)]],columns=['x','y','radius'])
        for ref in [False,True]:
            track=z[['ms','rx','ry']].rename(columns={'rx':'x','ry':'y'}) if ref else z
            step=np.max(np.linalg.norm(np.diff(track[['x','y']].values,axis=0),axis=1))
            assert step<.06
            checks=gaps(track,posts,.33,0,10).gap_mm.to_numpy().reshape(3,2).min(axis=1)
            truth=1000*row[[('ref' if ref else 'gap')+k for k in '012']].to_numpy(float)
            rows.append(dict(zip(keys,key),reference=int(ref),step_mm=step*1000,
                    max_error_mm=np.max(abs(checks-truth)),sign_flips=np.sum((checks<=0)!=(truth<=0))))
    data=pd.DataFrame(rows)
    data.to_csv(root/(prefix+'audit.csv'),index=False,float_format='%.10g')
    print(root,prefix,len(data)//2,'full trajectories, max discrepancy mm',data.max_error_mm.max(),
          'gate sign changes',data.sign_flips.sum())
    assert data.max_error_mm.max()<.15
if __name__=='__main__':
    audit(Path('results'),'')
    audit(Path('results'),'matched_')
    audit(Path('results/confirm'),'matched_')
