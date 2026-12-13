"""Compare two raw runs of matched.sh, ignoring wall-clock costs only."""
import csv,hashlib,sys
from pathlib import Path

def digest(directory):
    result=[]
    for extra in (0,50,100):
        for shard in 'ab':
            for name in ['gates','episodes','decisions','trace']:
                path=Path(directory)/str(extra)/shard/(name+'.csv')
                h=hashlib.sha256()
                with path.open() as source:
                    for i,row in enumerate(csv.DictReader(source),start=1):
                        row=[v for k,v in row.items() if k not in ['solve_ms','us1','us2']]
                        h.update((','.join(row)+'\n').encode())
                result.append((extra,shard,name,i,h.hexdigest()))
    return result

if __name__=='__main__':
    first,second=map(digest,sys.argv[1:3])
    assert first==second
    with open('results/repeat.csv','w') as stream:
        w=csv.writer(stream,lineterminator='\n')
        w.writerow(['extra','shard','log','rows','sha256'])
        w.writerows(first)
    print('repeat agrees for',len(first),'tables')
