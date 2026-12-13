"""Post-selection one-sided split calibration at the map level."""
import math
import pandas as pd
import numpy as np
from data import R,save

def cutoff(z):
    # Profile stratification. Take the maximum so inference needs no profile label.
    per=z.groupby(['profile','seed']).residual.max()
    assert len(per)==60
    bounds=[]
    for _,g in per.groupby(level=0):
        assert len(g)==30
        k=math.ceil(.90*(len(g)+1))
        bounds.append(np.sort(g)[k-1])
    return max(bounds)

def run():
    q=pd.read_csv(R/'choices.csv.gz')
    profile=pd.read_csv(R/'delays.csv',usecols=['seed','profile']).set_index('seed').profile
    q['profile']=q.seed.map(profile)
    q['residual']=q.score-q.actual
    rows=[]
    for rule,z in q[q.rule.isin(['fixed','planner','both','tail'])].groupby('rule'):
        cal=z[z.seed<=6220]
        test=z[z.seed>6220].copy()
        global_cut=cutoff(cal)
        local={k:cutoff(v) for k,v in cal.groupby(['C','P'])}
        test['local']=[local[k] for k in zip(test.C,test.P)]
        test['joint']=global_cut
        test['raw']=0.
        for level in ('raw','local','joint'):
            test['lower']=test.score-test[level]
            test['violation']=test.actual<test.lower-1e-8
            for (c,p),t in [((-1,-1),test)]+list(test.groupby(['C','P'])):
                missed=t.groupby('seed').violation.max()
                assert len(missed)==180
                for reserve in (0,10):
                    selected=t[t.lower>reserve]
                    rows.append(dict(rule=rule,level=level,C=c,P=p,reserve=reserve,n=len(t),
                        mean_adjustment=t[level].mean(),maps_covered=(~missed).sum(),
                        maps=len(missed),coverage_pct=100*(~missed).mean(),
                        released=len(selected),release_pct=100*len(selected)/len(t),
                        touches=selected.touch.sum(),failed=selected.failed.sum(),
                        below_reserve=(selected.actual<=reserve).sum(),
                        maps_below=selected.loc[selected.actual<=reserve,'seed'].nunique()))
    save(pd.DataFrame(rows),'coverage.csv')
if __name__=='__main__':run()
