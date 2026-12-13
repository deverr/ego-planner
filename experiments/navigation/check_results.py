"""Consistency checks and summaries for the two-map pilot."""
import csv
from pathlib import Path
from statistics import mean
out=Path(__file__).parent/'results'
with (out/'navigation.csv').open() as f:
    rows = list(csv.DictReader(f))
with (out/'prediction.csv').open() as f:
    predictions = list(csv.DictReader(f))
assert len(rows)==14 and len(predictions)==154
arms={'cv','raw','kf10','kf10+lp','multi','multi+lp'}
d = [r for r in rows if r['delay']=='50']
assert len(d)==12
assert len({r['map_sha256'] for r in rows})==2
for seed in ['1','2']:
    assert len({r['map_sha256'] for r in rows if r['seed']==seed})==1
    assert {r['mode'] for r in d if r['seed']==seed}==arms
for r in rows:
    assert int(r['cloud_frames'])>0 and int(r['trajectories'])>1
    name='s{seed}_d{delay}_{mode}'.format(**r)
    group = [x for x in predictions if x['run']==name]
    assert len(group)==len({x['method'] for x in group})==11
    assert all(int(x['missing_source'])==0 for x in group), name
    assert len({(x['n'],x['mean_age_ms']) for x in group})==1
    print(name, ' '.join(r[k] for k in ('strict','arrived','rmse_cm','min_cm','ref_min_cm','age50_ms','final_cm')))
for batch in [rows,d]:
    print('n',len(batch),'strict, arrived, pass20',*(sum(r[k]=='True' for r in batch) for k in ['strict','arrived','pass20']))
    print('reference within 20cm',sum(float(r['ref_min_cm'])<=20 for r in batch))
print('delayed replay, mean across runs')
for method in sorted({x['method'] for x in predictions}):
    ran=[x for x in predictions if '_d50_' in x['run'] and x['method']==method]
    print(method,*[round(mean(float(x[k]) for x in ran),5) for k in ['position_rmse_cm','velocity_rmse_cm_s']])
