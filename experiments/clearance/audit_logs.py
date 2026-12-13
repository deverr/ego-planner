"""Secondary audit of the original ROS recordings. No delay intervention."""
import csv
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'navigation'))
from score import aligned, index, map_path

def audit(f,n):
    od,c,e=aligned(f)
    # Compare both positions on exactly the same odometry timestamps.
    t=od[:,0]
    ref=np.column_stack([np.interp(t,c[:,0],x) for x in c[:,1:4].T])
    pos=od[:,1:4]
    tree=index(map_path(f))
    dr,idx=tree.query(ref)
    dx=tree.query(pos)[0]
    near=tree.data[idx]
    projected=((pos-ref)*(near-ref)).sum(axis=1)/np.maximum(dr,1.e-10)
    err=np.linalg.norm(pos-ref,axis=1)
    assert np.all(np.abs(dr-dx)<=err+1e-9)
    dt=np.diff(t, append=t[-1])
    safe=dr>.20
    breach=dx<=.20
    # Secondary endpoint: an entire 200 ms window around the observed
    # intrusion must be nominally free, to reduce phase-only coincidences.
    unsafe_times=t[~safe]
    k=np.searchsorted(unsafe_times,t-.1)
    q=np.searchsorted(unsafe_times,t+.1,side='right')
    guarded=(k==q)&(t>=t[0]+.1)&(t<=t[-1]-.1)
    assert np.all(~guarded|safe)
    return dict(run=f.name,timing_flag=float(n['distance_ratio'])<.9,
                motion_s=dt.sum(),nominal_inside_s=dt[~safe].sum(),
                actual_inside_s=dt[breach].sum(),both_inside_s=dt[breach&~safe].sum(),
                nominal_clear_actual_inside_s=dt[breach&safe].sum(),
                guard_clear_inside_s=dt[breach&guarded].sum(),
                nominal_inside_actual_clear_s=dt[~breach&~safe].sum(),
                p95_loss_cm=100*np.quantile(dr-dx,.95),
                pointwise_projection_mae_cm=100*np.abs(dr-dx-projected).mean(),
                closest_loss_cm=100*(dr.min()-dx.min()),
                max_tracking_cm=100*err.max())

if __name__=='__main__':
    base=Path(__file__).resolve().parent
    with (base.parent/'navigation/results/navigation.csv').open() as fh:
        catalog={'s{seed}_d{delay}_{mode}'.format(**r):r for r in csv.DictReader(fh)}
    rows=[audit(Path(sys.argv[1])/key,r) for key,r in sorted(catalog.items())]
    with (base/'results/ros_audit.csv').open('w') as out:
        w=csv.DictWriter(out,fieldnames=rows[0].keys(),lineterminator='\n')
        w.writeheader()
        for r in rows:
            w.writerow({k:round(float(x),6) if isinstance(x,(float,np.floating)) else x for k,x in r.items()})
