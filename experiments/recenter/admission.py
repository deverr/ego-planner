"""Before flight, compare the available half width with a policy-specific reserve."""
from analysis import endpoints,stats
from data import *
import math

def run():
    m,_,d=read()
    x=endpoints(m,d)
    x['half']=500*x.seed.map(m.set_index('seed').width)
    cal=x[x.split=='calibration'].copy()
    test=x[x.split=='validation'].copy()
    assert len(cal)==120*36 and len(test)==240*36
    scores=(cal.half-cal.gap).groupby([cal.seed,cal.rule]).max().unstack()
    assert scores.shape==(120,6)
    save(scores.reset_index(),'calibration.csv')
    rows=[]; effects=[];cuts=[]
    for level in ['q80','q90','q95','static20','open']:
        policies={}
        for rule,group in test.groupby('rule'):
            y=group.copy()
            if level=='open':threshold=0.
            elif level=='static20':threshold=20.
            else:
                rank=math.ceil((len(scores)+1)*int(level[1:])/100)
                threshold=float(np.sort(scores[rule])[rank-1])
            cuts.append(dict(level=level,rule=rule,reserve=threshold))
            y['launch']=100*(y.half>threshold)
            y['contact']=y.launch*(y.hit>0)
            y['done']=y.launch*(y.success2100>0)
            y['ontime']=y.launch*(y.ontime2100>0)
            y['unsafe10']=y.launch*(y.risk10>0)
            y['covered']=(y.half-y.gap<=threshold+1e-8)
            fly=y.launch>0
            rows.append(dict(level=level,rule=rule,reserve=threshold,n=len(y),released=fly.sum(),
                 rejected=(~fly).sum(),hits=(y.contact>0).sum(),completed=(y.done>0).sum(),
                 timeouts=(fly&(y.ontime==0)).sum(),launch=y.launch.mean(),contact=y.contact.mean(),
                 contact_flying=y.loc[fly,'hit'].mean(),done=y.done.mean(),unsafe10=y.unsafe10.mean(),
                 covered_maps=y.groupby('seed').covered.min().sum(),
                 maps_with_contact=y.groupby('seed').contact.max().gt(0).sum()))
            policies[rule]=y.set_index(K)[['launch','contact','done','unsafe10']].sort_index()
        for base in rules[:-1]:
            effects.append(dict(level=level,base=base,**stats(policies['twice'],policies[base])))
    save(pd.DataFrame(rows),'admission.csv')
    save(pd.DataFrame(effects),'admission_contrasts.csv')
    save(pd.DataFrame(cuts),'thresholds.csv')
    Path('build').mkdir(exist_ok=True)
    cut=next(z['reserve'] for z in cuts if z['rule']=='twice' and z['level']=='q90')
    (Path('build')/'reserve.inc').write_text('constexpr double reserve_mm=%.17g;\n'%cut)
if __name__=='__main__':run()
