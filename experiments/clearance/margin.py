"""Split calibration per controller. All model inputs are available pre-flight."""
import json
from pathlib import Path
import numpy as np

# Requested profile is known. No realized future delay, truth, yaw or seed.
DELAY = dict(zero=0,fixed20=20,fixed50=50,fixed70=70,fixed100=100,fifo50=50)
RULES = ('constant','speed_age','timing','geometry','unsigned','directed_linear','directed')

def features(rule,frame):
    # frame: velocity norm, signed normal projections of reference acceleration
    # and its componentwise quadratic at offsets 0, .25, .50, .75, 1 s before pass.
    v=np.asarray(frame['speed'],float)
    h=np.array([DELAY[p]/100 for p in frame['profile']])
    fifo=(np.asarray(frame['profile'])=='fifo50').astype(float)
    ones=np.ones_like(h)
    if rule=='constant': return ones[:,None]
    if rule=='speed_age': return (.1*h*v)[:,None]
    timing=[h,h*h,fifo]
    if rule=='timing': return np.column_stack([v,*timing,v*h,v*fifo])
    if rule not in RULES: raise ValueError(rule)
    keys='a' if rule=='directed_linear' else 'ab'
    normal=[np.asarray(frame[k+str(i)],float) for k in keys for i in range(5)]
    if rule=='geometry': return np.column_stack([v,*normal])
    if rule=='unsigned': normal=[np.abs(z) for z in normal]
    return np.column_stack([v,*timing,v*h,v*fifo,*normal,
                            *(z*t for t in timing for z in normal)])

def estimate(model,frame):
    if 'components' in model:
        return np.maximum.reduce([estimate(c,frame) for c in model['components']])
    X=features(model['rule'],frame)
    if model['rule']=='speed_age': return X[:,0]
    return X@model['weight']+model['bias']

def regress(rule,train):
    X=features(rule,train)
    mu=X.mean(axis=0)
    std=X.std(axis=0)
    std[std<1.e-9]=1.
    Z=(X-mu)/std
    y=np.array(train.loss)
    w=np.linalg.solve(Z.T@Z+1.*np.eye(Z.shape[1]),Z.T@(y-y.mean()))/std
    model=dict(rule=rule,weight=w.tolist(),bias=float(y.mean()-mu@w))
    return model

def calibrate(model,cal):
    model=dict(model)
    residual=cal.loss-estimate(model,cal)
    scores=np.sort(residual.groupby(cal.seed).max().to_numpy())
    rank=int(np.ceil((len(scores)+1)*.95))
    if rank>len(scores): raise ValueError('too few calibration groups')
    model['offset']=float(scores[rank-1])
    return model

def fit(rule,train,cal):
    return calibrate(regress(rule,train),cal)

def margin(model,frame):
    return np.maximum(0.,estimate(model,frame)+model['offset'])

def required_extra_m(arm,profile,velocity_xy,normal_xy,accel_history_xy,file=None,rule='envelope'):
    """Prototype screening of a single horizontal closest approach, in SI.
    normal points from reference to cylinder axis. Acceleration rows are in
    world XY at t*, t*-.25, ..., t*-1.0. Assumes the same simulated platform.
    """
    if file is None: file=Path(__file__).parent/'results/robust_models.json'
    model=json.loads(Path(file).read_text())[arm][rule]
    a=np.asarray(accel_history_xy,float)
    n=np.asarray(normal_xy,float)
    v=np.asarray(velocity_xy,float)
    if (a.shape!=(5,2) or n.shape!=(2,) or v.shape!=(2,) or
        not all(np.isfinite(x).all() for x in [a,n,v]) or
        abs(np.linalg.norm(n)-1)>1.e-6 or abs(n@v)>1.e-5):
        raise ValueError('need finite XY data and unit normal orthogonal to pass velocity')
    row={'speed':[np.linalg.norm(v)],'profile':[profile]}
    for i,x in enumerate(a):
        row['a'+str(i)]=[x@n]
        row['b'+str(i)]=[(x*np.abs(x))@n]
    return float(margin(model,row)[0])
