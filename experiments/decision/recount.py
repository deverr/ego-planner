"""Independent standard-library audit of candidate outcomes and information limits."""
import csv
import gzip
import math
from collections import defaultdict, Counter

def rows(file):
    op=gzip.open if file.endswith('.gz') else open
    with op('results/'+file,'rt') as f:
        yield from csv.DictReader(f)

def check(split,prefix,start,end,events):
    def keep(r):
        return start<=int(r['seed'])<=end
    def key(r):
        return r['seed'],r['profile'],r['event']
    outcomes=defaultdict(dict)
    for r in rows(prefix+'flights.csv.gz'):
        if not keep(r):continue
        a=r['action']
        assert a not in outcomes[key(r)]
        c=min(float(r['actual0']),float(r['actual1']))
        assert math.isfinite(c) and r['crosses']==r['inside']=='1'
        outcomes[key(r)][a]=c
    n=(end-start+1)*4*events
    assert len(outcomes)==n
    selected=defaultdict(dict)
    total=Counter()
    for r in rows(prefix+'choices.csv.gz'):
        if not keep(r):continue
        k=key(r)
        rule=r['rule']
        a=r['action']
        assert k not in selected[rule]
        selected[rule][k]=a
        c=outcomes[k][a]
        assert math.isclose(c,float(r['actual']),abs_tol=1e-11)
        assert (c<=0)==(r['touch']=='True')
        if rule=='oracle':assert c>=max(outcomes[k].values())-1.1e-9
        total[rule]+=int(c<=0)
    assert all(set(x)==set(outcomes) for x in selected.values())
    dates={r['seed']:int(r['change_ms']) for r in rows(prefix+'maps.csv')}
    schedules={(r['seed'],r['profile']):[int(r['r'+str(i)]) for i in range(301)]
               for r in rows('delays.csv') if keep(r)}
    groupings=[['steady','flip','stop'][:events],['quiet','onset','other'][:events]]
    bound=0
    loss=0
    for (seed,profile),queue in schedules.items():
        latest=5*max(i for i,t in enumerate(queue) if t<=1450)
        hidden=latest<=dates[seed]
        for group in groupings:
            keys=[(seed,profile,e) for e in group]
            tables=[outcomes[k] for k in keys]
            actions=set(tables[0])
            assert all(set(t)==actions for t in tables)
            best=min(max(t.values()) for t in tables)
            common=max(min(t[a] for t in tables) for a in actions)
            assert best>=common
            if hidden:
                loss+=best-common
                assert len({selected['t1450'][k] for k in keys})==1
                bound+=min(sum(t[a]<=0 for t in tables) for a in actions)
            else:
                bound+=sum(max(t.values())<=0 for t in tables)
    mm=loss*1000*events/n
    assert total['oracle']<=bound<=total['t1450']
    if split=='dense':
        ref=next(r for r in rows('sensitivity.csv') if r['pool']=='dense' and r['subset']=='all')
        assert all(total[k]==int(ref[k]) for k in ('clear','t1250','t1450','oracle'))
        assert int(ref['limit1450'])==bound and abs(float(ref['penalty_mm'])-mm)<1e-8
    else:
        reported={r['rule']:int(r['hits']) for r in rows('summary.csv') if r['event']=='all' and r['split']==split}
        assert dict(total)==reported
        f=[r for r in rows('frontier.csv') if r['split']==split and r['cut']=='1450' and r['reserve_mm']=='0']
        assert sum(int(r['bound_hits_at_zero']) for r in f)==bound
        assert abs(sum(float(r['hidden_tax_mm']) for r in f)/2-mm)<1e-8
    print(split,n,'tasks, oracle / 1450 limit / 1450 ridge / hidden loss (mm)',
          total['oracle'],bound,total['t1450'],round(mm,4))
if __name__=='__main__':
    check('test','',5181,5380,2)
    check('shift','',5381,5480,2)
    check('third','third_',5601,5760,3)
    check('dense','dense_',5601,5760,3)
