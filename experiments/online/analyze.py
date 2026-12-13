"""Verify paired runs and aggregate at the map level. Python 3.9+."""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent/'clearance'))
from margin import margin
import json

rules=['ego','zero','cm_1','cm_2','cm_3','cm_5','cm_8','constant','speed_age','envelope_geo','envelope']
tight_rules=["ego","zero","cm_2","envelope_geo","envelope","mismatch"]
keys=['seed','arm','profile','rule']
def parity(table,rules=rules):
    frozen=json.loads((root.parent/'clearance/results/robust_models.json').read_text())
    assert len(table)==24*len(rules)
    for q in table.itertuples():
        a=np.arange(5)*.4-.8+q.id*.5-.75
        row={'speed':[2.5],'profile':[q.profile]}
        for i,z in enumerate(a):
            row['a'+str(i)]=[z]
            row['b'+str(i)]=[z*abs(z)]
        if q.rule=='mismatch':
            row['profile']=[dict(zero='fixed100',fixed100='fifo50',fifo50='zero')[q.profile]]
            expected=margin(frozen[q.arm]['envelope'],row)[0]
        elif q.rule in ('ego','zero'): expected=0.
        elif q.rule.startswith('cm_'): expected=float(q.rule.split('_')[1])*.01
        else:expected=margin(frozen[q.arm][q.rule],row)[0]
        assert abs(expected-q.margin)<1e-10,(q,expected)

def verify(e,g,seeds,rules=rules):
    assert set(e.seed)==set(seeds) and len(e)==len(rules)*6*len(seeds)
    assert set(e.rule)==set(rules) and not e.duplicated(keys).any()
    assert set(e.profile)=={'zero','fixed100','fifo50'} and set(e.arm)=={'raw','kf10'}
    assert e.join_error.max()<1.e-7
    assert not g.duplicated(keys+['stage']).any()
    assert g.groupby(['seed','stage'])[['speed','y0','r0','y1','r1']].nunique().max().max()==1
    actual=g.assign(done=(g.status=='complete')).groupby(keys).done.sum()
    assert actual.equals(e.set_index(keys).stages.sort_index())
    assert (e.status.eq('complete')==((e.stages==3)&(e.end_error<=.5))).all()
    assert (e.gap.isna()==(e.stages==0)).all()
    assert (e.loc[e.stages>0,'gap'].le(0)==e.loc[e.stages>0,'inside_s'].gt(0)).all()
    for label,mean in [('zero',0.),('fixed100',102.5)]:
        assert np.allclose(e[(e.profile==label)&(e.stages>0)].age_ms,mean,atol=1.e-6)
    assert g[(g.rule!='ego')&(g.status=='complete')].slack.min()>.00099
    assert e[(e.rule!='ego')&(e.stages>0)].ref_gap.min()>.00098
    assert np.allclose(e[e.stages==3].length.gt(0),True)
    ref=e[e.rule=='ego'].groupby('seed').ref_length.agg(['min','max'])
    assert (ref['max']-ref['min']).abs().max()<1.e-7

def summarize(e,g,rules=rules):
    rows=[]; contrast=[]; boot=np.random.default_rng(31079)
    e['contact']=e.gap.le(0)
    e['safe']=e.status.eq('complete')&~e.contact
    for arm in ['raw','kf10']:
        for profile in ['all','zero','fixed100','fifo50']:
            a=e[e.arm==arm]
            if profile!='all':a=a[a.profile==profile]
            pivot=a.set_index(['seed','profile','rule'])
            new=pivot.xs('envelope',level='rule')
            for rule in rules:
                r=a[a.rule==rule]
                passed=r[r.safe]
                done=r[r.stages==3]
                rows.append(dict(arm=arm,profile=profile,rule=rule,n=len(r),safe=len(passed),
                    safe_pct=100*r.safe.mean(),contact=r.contact.sum(),ego_failed=(r.status=='ego_failed').sum(),
                    rejected=(r.status=='no_candidate').sum(),miss=(r.status=='miss').sum(),
                    finished=len(done),gap_done_median_cm=100*done.gap.median(),neg_ref=r.ref_gap.le(0).sum(),
                    mean_rmse_done_cm=100*done.rmse.mean(),mean_length_safe_m=passed.length.mean()))
                if rule=='envelope' or profile!='all':continue
                base=pivot.xs(rule,level='rule')
                x=(new.safe.astype(int)-base.safe.astype(int)).groupby('seed').mean()*100
                limits=np.quantile(boot.choice(x.to_numpy(),(10000,len(x))).mean(axis=1),[.025,.975])
                common=base.safe&new.safe
                contrast.append(dict(arm=arm,baseline=rule,delta_pp=x.mean(),low_pp=limits[0],high_pp=limits[1],
                    gained=(new.safe&~base.safe).sum(),lost=(~new.safe&base.safe).sum(),common=common.sum(),
                    length_diff_cm=100*(new.length-base.length)[common].mean(),
                    ref_diff_cm=100*(new.ref_length-base.ref_length)[common].mean(),
                    gap_diff_cm=100*(new.gap-base.gap)[common].mean()))
    timing=[]
    for rule,d in g.groupby('rule'):
        ok=d[d.status=='complete']
        timing.append(dict(rule=rule,n=len(d),accepted=len(ok),median_ego_ms=d.ego_ms.median(),
            median_scan_ms=d.scan_ms.median(),p95_scan_ms=d.scan_ms.quantile(.95),
            p95_total_ms=(d.ego_ms+d.scan_ms).quantile(.95),mean_requested_max_cm=100*ok.max_req.mean(),
            mean_scale=ok.scale.mean()))
    return pd.DataFrame(rows),pd.DataFrame(contrast),pd.DataFrame(timing)

if __name__=='__main__':
    narrow='--narrow' in sys.argv
    if narrow:sys.argv.remove('--narrow')
    out=root/'results'/('narrow' if narrow else '')
    out.mkdir(exist_ok=True)
    if narrow:rules=tight_rules
    if len(sys.argv)>1:
        paths=[Path(sys.argv[1])/s for s in ('a','b')]
        for p in paths:parity(pd.read_csv(p/'parity.csv'),rules)
        for name in ['episodes','gates','trace']:
            data=pd.concat([pd.read_csv(p/(name+'.csv')) for p in paths],ignore_index=True)
            data.to_csv(out/(name+'.csv'),index=False,float_format='%.13g')
        (out/'parity.csv').write_bytes((paths[0]/'parity.csv').read_bytes())
    parity(pd.read_csv(out/'parity.csv'),rules)
    e=pd.read_csv(out/'episodes.csv')
    g=pd.read_csv(out/'gates.csv')
    verify(e,g,range(1101,1161) if narrow else range(1001,1061),rules)
    for frame,key in zip(summarize(e,g,rules),['summary','contrast','timing']):
        frame.to_csv(out/(key+'.csv'),index=False,float_format='%.8g')
    print('Validated',len(e),'trials,',len(g),'calls,',len(rules)*24,'frozen-model checks')
