"""Offline XY clearance diagnostic. No ROS, device connection or actuation."""
import argparse
import numpy as np
import pandas as pd

def gaps(trace,posts,radius,error,max_interval):
    p=trace[['x','y']].to_numpy(float)
    ms=trace.ms.to_numpy(float)
    cols=posts[['x','y','radius']].to_numpy(float)
    if (len(ms)<2 or not len(cols) or not np.isfinite(p).all() or not np.isfinite(cols).all()
        or not np.isfinite(ms).all() or not np.isfinite([radius,error,max_interval]).all()
        or radius<=0 or error<0 or min(cols[:,2])<=0):
        raise ValueError('invalid data, geometry or uncertainty')
    dt=np.diff(ms)
    if dt.min()<=0 or dt.max()>max_interval:
        raise ValueError('timestamps must increase with no excessive gaps')
    v=np.diff(p,axis=0)
    v2=np.sum(v*v,axis=1)
    rows=[]
    for x,y,r in cols:
        delta=p[:-1]-[x,y]
        alpha=np.clip(-np.sum(delta*v,axis=1)/np.maximum(v2,1e-24),0,1)
        gap=np.linalg.norm(delta+alpha[:,None]*v,axis=1)-r-radius
        i=np.argmin(gap)
        rows.append((x,y,r,ms[i]+dt[i]*alpha[i],gap[i]*1000,gap[i]*1000-error))
    return pd.DataFrame(rows,columns=['x','y','radius','closest_ms','gap_mm','gap_minus_error_mm'])

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track',help='one independent track in ms,x,y')
    parser.add_argument('posts',help='one row per vertical post in x,y,radius')
    parser.add_argument('--radius-m',type=float,required=True)
    parser.add_argument('--error-mm',type=float,required=True)
    parser.add_argument('--max-interval-ms',type=float,required=True)
    a=parser.parse_args()
    print(gaps(pd.read_csv(a.track),pd.read_csv(a.posts),a.radius_m,a.error_mm,a.max_interval_ms).to_csv(index=False),end='')
