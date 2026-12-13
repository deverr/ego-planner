#!/usr/bin/env python3
"""Score recorded EGO flights offline, including timeouts and penetrations."""
import argparse, csv, hashlib, json, sys
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

def data(folder, key):
    return np.loadtxt(folder/(key+'.csv'), delimiter=',', skiprows=1, ndmin=2)

@lru_cache(maxsize=3)
def index(path):
    return cKDTree(np.loadtxt(path, delimiter=',', skiprows=1,ndmin=2))

def map_path(folder):
    direct = folder/'map.csv'
    if direct.exists():
        return direct
    return folder.parent/('map_'+(folder/'map.sha256').read_text().strip()+'.csv')

def closest(tree, p):
    # Exact minimum over the piecewise linear path. A point improving the
    # endpoint upper bound lies within bound + half segment of the midpoint.
    distances = tree.query(p)[0]
    best = distances.min()
    step = np.diff(p,axis=0)
    mid = p[:-1] + .5*step
    radius = best + .5*np.linalg.norm(step,axis=1)
    ids = tree.query_ball_point(mid,radius+1e-10)
    for i, candidates in enumerate(ids):
        if not candidates:
            continue
        v = step[i]
        dp = tree.data[candidates]-p[i]
        u = np.clip((dp@v)/max(v@v,1e-30),0.,1.)
        best = min(best,np.linalg.norm(dp-u[:,None]*v,axis=1).min())
    return float(best), distances

def gates(p):
    # Broad route check only. The preset global waypoints are not hard
    # constraints on every local spline.
    i = 0
    for goal in [(-15,0,1),(0,15,1),(15,0,1),(0,-15,1),(-15,0,1)]:
        hit = np.flatnonzero(np.linalg.norm(p[i:]-goal,axis=1)<2.)
        if not len(hit):
            return False
        i += int(hit[0])+1
    return True

def aligned(folder):
    od = data(folder,'truth')
    cmd = data(folder,'command')
    for x in [od,cmd]:
        if len(x)<2 or not np.isfinite(x).all() or np.any(np.diff(x[:,0])<0):
            raise ValueError('missing or invalid time series in '+str(folder))
    # Interpolate actual position at command source time, never delayed odom.
    c = cmd[(cmd[:,0]>=od[0,0]) & (cmd[:,0]<=od[-1,0])]
    # Use a common motion window to avoid rewarding long end hovers.
    moving = np.flatnonzero(np.linalg.norm(c[:,4:7],axis=1)>1e-4)
    if not len(moving):
        raise ValueError('no moving command in '+str(folder))
    c = c[:moving[-1]+1]
    t = c[:,0]
    xyz = np.column_stack([np.interp(t,od[:,0],v) for v in od[:,1:4].T])
    err = np.linalg.norm(xyz-c[:,1:4],axis=1)
    od = od[(od[:,0]>=t[0]) & (od[:,0]<=t[-1])]
    return od,c,err

def score(folder):
    meta = json.loads((folder/'meta.json').read_text())
    args = dict(x.split(':=') for x in meta['args'])
    od,c,err = aligned(folder)
    t = c[:,0]
    p = od[:,1:4]
    age = data(folder,'age')
    age = age[(age[:,0]>=t[0]) & (age[:,0]<=t[-1]),1]
    cloud = data(folder,'cloud')
    cloud = cloud[(cloud[:,0]>=t[0]) & (cloud[:,0]<=t[-1]) & (cloud[:,1]>0)]
    path = map_path(folder)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if path.name!='map.csv' and digest not in path.name:
        raise ValueError('map hash mismatch')
    tree = index(path)
    min_d,ds = closest(tree,p)
    ref_d,_ = closest(tree,c[:,1:4])
    ordered=gates(p)
    full = data(folder,'truth')
    # Compare geometric travel to the velocity integral on ROS timestamps.
    # A fixed-dt simulator can lag wall time when it misses deadlines.
    vi = np.linalg.norm((full[1:,4:7]+full[:-1,4:7])*.5,axis=1)
    arc = np.linalg.norm(np.diff(full[:,1:4],axis=0),axis=1).sum()
    ratio = arc / np.dot(vi,np.diff(full[:,0]))
    tail = full[full[:,0]>=full[-1,0]-.95]
    goal = (-15,0,1)
    goal_error = np.linalg.norm(tail[:,1:4]-goal,axis=1)
    arrived = bool(ordered and tail[-1,0]-tail[0,0]>.9 and
                   goal_error.max()<.5 and np.linalg.norm(tail[:,4:7],axis=1).max()<.3)
    complete = meta['status']=='settled' and ordered
    return dict(seed=args['seed'],mode=args['age_compensation'],delay=args['odom_delay_ms'],
        jitter=args['odom_jitter_ms'],jseed=args['jitter_seed'],status=meta['status'],
        gates=ordered,strict=complete,arrived=arrived,pass20=arrived and min_d>.2 and len(cloud)>0,
        duration_s=t[-1]-t[0],path_m=np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),
        rmse_cm=np.sqrt(np.mean(err**2))*100,p95_cm=np.percentile(err,95)*100,
        age50_ms=np.median(age),age95_ms=np.percentile(age,95),over120_pct=100*np.mean(age>120.0001),
        min_cm=min_d*100,ref_min_cm=ref_d*100,
        below20_s=np.sum(np.diff(od[:,0])*(ds[:-1]<=.2)),
        trajectories=len(np.unique(c[:,-1])),cloud_frames=len(cloud),odometry=len(od),
        commands=len(c),age_samples=len(age),max_gap_ms=1000*np.max(np.diff(od[:,0])),
        emergency=(folder/'ego_planner_node.log').read_text(errors='ignore').count('to EMERGENCY_STOP'),
        z_max_m=p[:,2].max(),final_cm=goal_error[-1]*100,distance_ratio=ratio,map_sha256=digest)

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('root',type=Path)
    a=ap.parse_args()
    writer=None
    for meta in sorted(a.root.glob('*/meta.json')):
        row=score(meta.parent)
        if writer is None:
            writer=csv.DictWriter(sys.stdout,fieldnames=list(row),lineterminator='\n')
            writer.writeheader()
        writer.writerow({k: round(float(v),5) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})
