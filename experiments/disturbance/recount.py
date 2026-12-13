"""Independent safety counts, using raw named columns and no pandas group operations."""
import csv,gzip,collections
from pathlib import Path
root=Path('results')
for prefix in ['','variable_','holdout_']:
    counts=collections.Counter()
    def update(key,safe,touch):
        counts[key,'safe']+=int(safe)
        counts[key,'touch']+=int(touch)
        counts[key,'n']+=1
    with gzip.open(root/(prefix+'trials.csv.gz'),'rt') as f:
        for row in csv.DictReader(f):
            arm,m,p,e=row['arm'],row['method'],row['profile'],row['event']
            suite=prefix[:-1] or ('nominal' if int(row['seed'])<=4260 else 'mismatch')
            hit=float(row['actual0'])<=0 or float(row['actual1'])<=0
            good=not hit and int(row['inside'])==1 and int(row['crosses'])==1
            for clock in [p,'both']:update((suite,arm,e,clock,m),good,hit)
    with open(root/(prefix+'summary.csv')) as f:
        for row in csv.DictReader(f):
            key=tuple(row[k] for k in ['suite','arm','event','delay','method'])
            for col in ['n','touch','safe']:assert counts[key,col]==int(row[col])
    print(prefix or 'first','all counts verified')
with gzip.open(root/'admission.csv.gz','rt') as f:
    counts.clear()
    for row in csv.DictReader(f):
        accept=float(row['gap'])>float(row['q'])
        hit=accept and float(row['actual'])<=0
        for event in [row['event'],'all']:
            update((row['arm'],row['method'],row['policy'],event),accept and not hit,hit)
with open(root/'margins.csv') as f:
    for row in csv.DictReader(f):
        key=tuple(row[k] for k in ['arm','method','policy','event'])
        for col in ['n','touch','safe']:assert counts[key,col]==int(row[col])
print('admission counts verified')
