"""Replay the estimator on measured velocity and issued force only, in Python."""
from analyze import *
import hashlib

def impulse(commands):
    # Independent time-domain actuator integration, one command every five steps.
    acc=vel=fy=total=0.
    out=[0.]
    for u in commands.tolist():
        for _ in range(5):
            acc+=.03*((u-fy-.07*vel)/.00264-acc)
            vel+=acc*.001
            fy+=vel*.001
            total+=fy*.001
        out.append(total)
    return np.array(out[:-1])

def slope(momentum,cmd,j,end,n):
    # Least-squares fit with centered time in seconds.
    t=np.arange(-n//2,n//2+1)*.005
    y=momentum[j[:,None]+np.arange(-n,1)]-cmd[end[:,None]+np.arange(-n,1)]
    return np.clip((y@t)/(t@t),-.35,.35)

def smooth(vals,idx,tau):
    val=0.
    out=[]
    for u,h in zip(vals,np.diff(idx,prepend=idx[0]-1)):
        val=val+(1-np.exp(-.005*h/tau))*(u-val)
        out.append(val)
    return np.array(out)

def replay(g,method,received):
    cmd=impulse(g.command.to_numpy())
    p=.98*g.vy.to_numpy()+np.cumsum(.1*3.14159265*.26**2*.005*g.speed.to_numpy()*g.vy.to_numpy())
    j=received-1
    now=np.where((j>=60)&(np.diff(j,prepend=-1)>0))[0]
    used=j[now]
    end=now if method=='current' else used
    slow=smooth(slope(p,cmd,used,end,60),used,.060)
    ix=np.searchsorted(now,np.arange(800),side='right')
    z=np.r_[0.,slow][ix]
    if method in ('fast','fixed','lead'):
        short=smooth(slope(p,cmd,used,end,32),used,.020)
        zfast=np.r_[0.,short][ix]
        if method=='fast':return zfast
        age=.060 if method=='fixed' else .005*(np.arange(800)-j)
        z=np.clip(z+np.minimum(3.,(.210+age)/.110)*(zfast-z),-.35,.35)
    return z

def check(prefix,queues):
    tr=pd.read_csv(R/(prefix+'trace.csv.gz'))
    maps=pd.read_csv(R/(prefix+'maps.csv')).set_index('seed')
    rows=pd.read_csv(R/(prefix+'trials.csv.gz')).set_index(IDX)
    clocks=np.arange(800)*5
    worst=0.
    n=0
    for key,g in tr.groupby(IDX,sort=False):
        seed,arm,profile,event,method=key
        info=maps.loc[seed]
        rec=queues[seed,profile]
        assert np.array_equal(g.ms,clocks) and np.array_equal(rec,g.received)
        assert np.allclose(g.age,np.where(rec>0,clocks-5*(rec-1),-1),atol=1e-8)
        initial=.22*info.sign if event not in ('onset','quiet') else 0.
        final=0 if event in ('quiet','stop') else .22*info.sign*(-1 if event=='flip' else 1)
        assert np.allclose(g.force,np.where(clocks<info.change_ms,initial,final))
        row=rows.loc[key]
        assert abs(row.pre_mae-abs(g.applied-g.force).iloc[140:250].mean())<1e-9
        assert abs(row.post_mae-abs(g.applied-g.force).iloc[330:430].mean())<1e-9
        if method in ('integral','base'):continue
        applied=replay(g,method,rec)
        worst=max(worst,abs(applied-g.applied.to_numpy()).max())
        n+=1
    assert n>0 and worst<1e-8
    for (seed,profile),g in rows.reset_index().groupby(['seed','profile']):
        rec=queues[seed,profile]
        age=clocks[:251]-5*(rec[:251]-1)
        assert np.allclose(g.age,age[-1],atol=1e-8)
        assert np.allclose(g.mean_age,age[rec[:251]>0].mean(),atol=1e-8)
    return dict(flights=len(rows),traces=len(tr)//800,independent_replays=n,
                max_abs_replay_error_N=float(worst),maps=len(maps))

def main():
    schedules=pd.read_csv(R/'delays.csv')
    queues={}
    ticks=np.arange(800)*5
    for row in schedules.itertuples(index=False,name=None):
        r=np.array(row[4:])
        assert (r>=ticks).all() and (np.diff(r)>=0).all()
        queues[row[:2]]=np.searchsorted(r,ticks,side='right')
    assert len(queues)==1000
    stats={p or 'first':check(p,queues) for p in ['','variable_','holdout_']}
    stats['weights_sha256']=hashlib.sha256((R/'models.json').read_bytes()).hexdigest()
    (R/'audit.json').write_text(json.dumps(stats,indent=2)+'\n')
    print(stats)
if __name__=='__main__':main()
