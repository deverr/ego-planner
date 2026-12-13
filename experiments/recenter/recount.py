"""Independent counts from closed-loop pillar distances. Standard library only."""
from collections import defaultdict
from csv import DictReader
import gzip
from math import ceil,isclose

def read(name):
    with (gzip.open if name.endswith('.gz') else open)('results/'+name,'rt') as f:
        yield from DictReader(f)
def check():
    totals=defaultdict(list)
    flight={}
    widths={int(r['seed']):500*float(r['width']) for r in read('test_maps.csv.gz')}
    assert len(widths)==720
    for r in read('test_samples.csv.gz'):
        seed=int(r['seed'])
        tag=('main' if seed<=7456 else 'shift' if seed<=7576 else 'calibration' if seed<=7696 else 'validation')
        key=seed,r['event'],r['rule']
        assert key not in flight
        clearance=1000*min(float(r['g0']),float(r['g1']))
        hit=clearance<=0
        passed=int(r['crosses'])==int(r['inside'])==1 and float(r['zmin'])>0
        ok=passed and not hit and 0<float(r['cross_ms'])<=2100
        flight[key]=(hit,ok,clearance)
        totals[tag,r['rule']].append((seed,hit,ok,clearance))
    assert len(flight)==25920 and len(totals)==24
    for row in read('summary.csv'):
        if row['by']!='all':continue
        data=totals[row['split'],row['rule']]
        assert len(data)==int(row['n'])
        assert sum(t[1] for t in data)==int(row['hits'])
        assert sum(t[2] for t in data)==int(row['success'])
        assert isclose(sum(t[3] for t in data)/len(data),float(row['gap']),abs_tol=1e-7)
    for row in read('admission.csv'):
        rule=row['rule']
        level=row['level']
        score=defaultdict(list)
        for seed,hit,ok,g in totals['calibration',rule]:
            score[seed].append(widths[seed]-g)
        order=sorted(map(max,score.values()))
        assert len(order)==120
        cut=order[ceil(121*int(level[1:])/100)-1] if level.startswith('q') else (20 if level=='static20' else 0)
        assert isclose(cut,float(row['reserve']),abs_tol=1e-8)
        flown=[t for t in totals['validation',rule] if widths[t[0]]>cut]
        assert len(flown)==int(row['released'])
        assert sum(t[1] for t in flown)==int(row['hits'])
        assert sum(t[2] for t in flown)==int(row['completed'])
    print('Independent recount passed: 25,920 closed-loop outcomes and 30 admission settings.')
if __name__=='__main__':check()
