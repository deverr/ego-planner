"""Recount decisions and safety outcomes with only the Python standard library."""
import csv
import gzip
from collections import defaultdict
from math import isclose

def rows(name):
    with (gzip.open if name.endswith('.gz') else open)('results/'+name,'rt') as f:
        yield from csv.DictReader(f)

def key(r):
    return int(r['seed']),r['event'],int(r['C'])

def clearance(r):
    return min(float(r['actual0']),float(r['actual1']))*1000

def run():
    ref=defaultdict(list)
    for r in rows('routes.csv.gz'):
        ref[int(r['seed']),int(r['action'])].append(1000*float(r['gap']))
    outcomes=defaultdict(dict)
    for r in rows('samples.csv.gz'):
        k=key(r)
        if k[0]>6220:outcomes[k][int(r['action'])]=clearance(r)
    assert len(outcomes)==3240
    opt=defaultdict(dict)
    for r in rows('scores.csv.gz'):
        k=key(r)
        if k[0]<=6220:continue
        a=int(r['action'])
        values={name:float(r[name]) for name in ('planner','both','tail')}
        values.update(fixed=min(ref[k[0],a]),oracle=outcomes[k][a])
        opt[k,int(r['P'])][a]=values
    assert len(opt)==16200
    report=defaultdict(list)
    for r in rows('choices.csv.gz'):
        k=key(r)
        if k[0]<=6220:continue
        p=int(r['P'])
        rule=r['rule']
        candidates=opt[k,p]
        assert set(candidates)==set(outcomes[k])
        best=max(val[rule] for val in candidates.values())
        a=int(r['action'])
        assert best-candidates[a][rule]<=1.001e-7
        assert all(best-v[rule]>=.999e-7 for j,v in candidates.items() if j<a)
        g=outcomes[k][a]
        assert isclose(g,float(r['actual']),abs_tol=1e-8)
        report[rule,k[2],p].append(g)
    assert len(report)==75
    for r in rows('summary.csv'):
        v=report[r['rule'],int(r['C']),int(r['P'])]
        assert len(v)==1080 and int(r['hits'])==sum(x<=0 for x in v)
        assert abs(sum(v)/1080-float(r['actual']))<1e-8
    replay=defaultdict(list)
    for r in rows('horizon.csv.gz'):
        k=key(r)
        a=int(r['action'])
        assert min(ref[k[0],a])>=max(min(ref[k[0],j]) for j in outcomes[k])-1.001e-7
        g=clearance(r)
        if r['variant']=='original':assert abs(g-outcomes[k][a])<1e-8
        replay[r['variant'],k[2]].append(g)
    assert len(replay)==12
    for r in rows('horizon_summary.csv'):
        v=replay[r['variant'],int(r['C'])]
        assert len(v)==1080 and int(r['hits'])==sum(x<=0 for x in v)
        assert abs(sum(v)/1080-float(r['actual']))<1e-8
    ramp=defaultdict(list)
    for r in rows('ramp_samples.csv.gz'):
        ramp[r['variant'],int(r['C'])].append(clearance(r))
    assert len(ramp)==12 and all(len(g)==720 for g in ramp.values())
    for r in rows('ramp_summary.csv'):
        v=ramp[r['variant'],int(r['C'])]
        base=ramp[r['baseline'],int(r['C'])]
        assert int(r['hits'])==sum(x<=0 for x in v)
        assert int(r['base_hits'])==sum(x<=0 for x in base)
        assert abs((sum(v)-sum(base))/720-float(r['actual_delta']))<1e-8
    print('Recounted 75 policy cells, 12 fixed-route cells and 12 fresh-map cells.')
if __name__=='__main__':run()
