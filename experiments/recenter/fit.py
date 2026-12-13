"""Fit signed closed-loop response and the matched discrete baseline, training maps only."""
from data import *
import sys,json
from sklearn.ensemble import HistGradientBoostingRegressor

def canonical(x):
    return np.where(abs(x)<1e-9,0.,x).astype(np.float32).astype(float)

def tree(x,y,complexity=15,rounds=140):
    est=HistGradientBoostingRegressor(max_leaf_nodes=complexity,max_iter=rounds,
        learning_rate=.08,early_stopping=False,random_state=181).fit(x,y)
    raw=[]
    for row in est._predictors:
        raw.append([[int(z['feature_idx']),float(z['num_threshold']),int(z['left']),int(z['right']),
                    int(z['is_leaf']),float(z['value'])] for z in row[0].nodes])
    return dict(offset=est._baseline_prediction.item(),trees=raw)

def expanded(x):
    age=(x[:,:3]-100.)*.01
    return np.column_stack([x]+[x[:,8:]*a[:,None] for a in age.T])

def response(x,y):
    x=canonical(x)
    design=expanded(x)
    mu=design.mean(axis=0)
    sd=design.std(axis=0)
    sd[sd<1e-7]=1.
    u=(design-mu)/sd
    w=np.linalg.solve(u.T@u+35.*np.eye(u.shape[1]),u.T@(y-y.mean()))/sd
    return dict(**tree(x,y,9,100),w=w.tolist(),intercept=float(y.mean()-mu@w))

def baseline_inputs(d,r,m):
    z=d[d.action<7].merge(r,on=['seed','action']).copy()
    direction=z.seed.map(np.sign(m.set_index('seed').y0-m.set_index('seed').y1))
    y=1000*(z.gap-np.where(z.side==0,z.g0,z.g1))
    cols=[z.gap,z.time,z.speed,z.nx,direction*z.ny]
    for i in range(5):
        cols.extend([z.nx*z[f'ax{i}'],z.ny*z[f'ay{i}']])
    return canonical(np.column_stack([z[X(1)],*cols])),y

def fit(m,r,d):
    assert d.seed.max()==7216
    y=(d.g1-d.g0)*500.
    base=d[(d.action<2)&(d.a.abs()<1e-7)].copy()
    assert len(base)==len(m)*6
    center=base.assign(target=y.loc[base.index]).set_index(K).target
    paired=y-d.join(center,on=K).target
    # Unit response in physical mm per control point mm, not a geometric derivative.
    a=d.action.isin([2,3])&(d.a.abs()>3.)
    b=d.action.isin([7,8])&(d.b.abs()>3.)
    gain1=(paired[a]/d.a[a]).median()
    gain2=(paired[b]/d.b[b]).median()
    assert gain1>.05 and gain2>.01
    print('paired gains',gain1,gain2,'from',sum(a),sum(b))
    points=d.action.isin([2,3])|d.index.isin(base.index)
    out={'gain1':float(gain1),'gain2':float(gain2)}
    out['first']=response(base[X(1)].to_numpy(),y[base.index].to_numpy())
    out['second']=response(d.loc[points,X(2)].to_numpy(),(y[points]-gain1*d.a[points]).to_numpy())
    out['discrete']=tree(*baseline_inputs(d,r,m))
    (R/'models.json').write_text(json.dumps(out,allow_nan=False)+'\n')
    return out

def export(out):
    Path('build').mkdir(exist_ok=True)
    with open('build/recenter.inc','w') as f:
        f.write('struct Node {int feature; double threshold; int left,right,leaf; double value;};\n')
        for n in ['gain1','gain2']:f.write('constexpr double %s=%.17g;\n'%(n,out[n]))
        for key in ['first','second','discrete']:
            model=out[key]
            f.write('inline double %s(const Features& x){\n'%key)
            f.write('static constexpr Node trees[][29]={\n')
            for nodes in model['trees']:
                assert len(nodes)<=29
                f.write('{'+','.join('{%d,%.17g,%d,%d,%d,%.17g}'%tuple(z) for z in nodes)+'},\n')
            f.write('};\ndouble y=%.17g;\n'%model['offset'])
            f.write('for(const auto& t:trees){int i=0;while(!t[i].leaf){auto& n=t[i]; i=x.at(n.feature)<=n.threshold?n.left:n.right;}y+=t[i].value;}\n')
            if 'w' in model:
                f.write('static constexpr double w[]={'+','.join(format(v,'.17g') for v in model['w'])+'};\n')
                f.write('double z=%.17g;int i=0;for(double v:x) z+=w[i++]*v;\n'%model['intercept'])
                f.write('for(int a=0;a<3;++a)for(int k=8;k<46;++k)z+=w[i++]*x[k]*((x[a]-100.)*.01);\n')
                f.write('if(i!=sizeof(w)/sizeof(double))throw std::logic_error("dimension");return .7*z+.3*y;}\n')
            else:f.write('return y;}\n')

if __name__=='__main__':
    export(fit(*read(True,sys.argv[1] if len(sys.argv)>1 else None)))
