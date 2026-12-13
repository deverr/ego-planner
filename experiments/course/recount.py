"""Check every mission count directly from per-gate logs, standard library only."""
from collections import Counter,defaultdict
from csv import DictReader
import gzip
from math import isclose
from pathlib import Path

def read(path):
    with (gzip.open if path.suffix=='.gz' else open)(path,'rt') as f:
        yield from DictReader(f)

def check(root,prefix,limit,n):
    records=defaultdict(Counter)
    unique=set()
    for row in read(root/(prefix+'episodes.csv.gz')):
        seed=int(row['seed'])
        split='main' if seed<=limit else 'shift'
        extra=int(row['extra']) if prefix else None
        key=(seed,row['rule'],extra)
        assert key not in unique
        unique.add(key)
        complete=int(row['done'])==3
        times=[float(row['when'+k]) for k in '012']
        passes=0<times[0]<times[1]<times[2] and all(row[f+k]=='1' for f in ['crosses','inside'] for k in '012')
        gap=min(float(row['gap'+k]) for k in '012')
        safe=(complete and passes and gap>0 and float(row['minz'])>0 and int(row['ms'])<=13000
              and float(row['error'])<=.5)
        strict=safe and int(row['violation'])==0 and float(row['join'])<1e-6
        for group in ([split,'all'] if prefix else [split]):
            records[group,row['rule'],extra].update(dict(n=1,success=safe,hits=gap<=0,strict=strict,
                plan_fail=not complete,late=complete and int(row['ms'])>13000,miss=complete and not passes,
                gap=1000*gap if complete else 0))
    assert len(unique)==n
    for row in read(root/(prefix+'summary.csv')):
        if not prefix and row['by']!='all':continue
        c=records.pop((row['split'],row['rule'],int(row['extra']) if prefix else None))
        assert int(row['hits'])==c['hits'] and int(row['safe' if prefix else 'success'])==c['success']
        assert int(row['maps' if prefix else 'n'])==c['n']
        assert isclose(c['gap']/(c['n']-c['plan_fail']),float(row['gap_mm']),abs_tol=1e-8)
        if not prefix:
            for name in ['strict','late','miss','plan_fail']:assert int(row[name])==c[name]
    assert not records
    print(root,prefix+'episodes',len(unique),'verified')
if __name__=='__main__':
    check(Path('results'),'',8340,2880)
    check(Path('results'),'matched_',9160,2880)
    check(Path('results/confirm'),'matched_',10324,5832)
