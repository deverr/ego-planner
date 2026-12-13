"""Out-of-distribution test on triplets. No third-batch labels used for fitting."""
from model import *
from sklearn.ensemble import HistGradientBoostingRegressor
from sklearn import __version__

def export_tree(est):
    # Only continuous features without NaNs are used. Keep actual floating thresholds.
    assert not est.is_categorical_.any() if est.is_categorical_ is not None else True
    raw=[]
    for tree in est._predictors:
        nodes=tree[0].nodes
        raw.append([[int(z['feature_idx']),float(z['num_threshold']),int(z['left']),int(z['right']),
                     int(z['is_leaf']),float(z['value'])] for z in nodes])
    data=dict(version=__version__,bias=float(est._baseline_prediction.item()),trees=raw)
    (R/'forest.json').write_text(json.dumps(data,allow_nan=False)+'\n')

def side_data(r,o,d):
    return d.merge(r,on=['seed','action']).merge(o,on=K).sort_values(AK+['side']).reset_index(drop=True)

def main(folder):
    m,r,o,d=read()
    x=side_data(r,o,d[d.seed<=5180])
    assert x.seed.max()==5180
    extra,r2,o2,d2=read(folder,True)
    y=side_data(r2,o2,d2)
    assert y.seed.min()==5601
    ref=json.loads((R/'coefficients.json').read_text())
    labels=x.gap-np.where(x.side==0,x.actual0,x.actual1)
    groups=[x.seed,x.profile,x.event.isin(['steady','flip']),x.action,x.side]
    worst=labels.groupby(groups).transform('max')
    hidden=1450-x.age1450<=x.seed.map(m.set_index('seed').change_ms)
    targets={'t1450':labels,'robust':labels.where(~hidden,worst),'always':worst}
    out=y[AK].drop_duplicates().reset_index(drop=True)
    def add(k,pred):
        out[k]=(y.gap.to_numpy()-pred).reshape(-1,2).min(1)
    add('clear',0.)
    models={}
    def arrays(t,k):
        a=features(x,t,k)
        z=features(y,t,k)
        assert list(a)==list(z)
        return np.column_stack(list(a.values())),np.column_stack(list(z.values()))
    tr,te=arrays(1450,'full')
    for label,z in targets.items():
        model=fit(tr,z.to_numpy())
        if label=='t1450':assert np.allclose(model['w'],ref['t1450']['w'])
        models[label]=model
        add(label,predict(te,model))
    (R/'paired_models.json').write_text(json.dumps(models,indent=1,allow_nan=False)+'\n')
    add('t1250',predict(arrays(1250,'full')[1],ref['t1250']))
    for key,t,k in [('tree1250',1250,'full'),('tree1450',1450,'full'),('tree_no_clock',1450,'no_clock')]:
        a,z=arrays(t,k)
        est=HistGradientBoostingRegressor(max_iter=140,max_leaf_nodes=15,learning_rate=.08,
                              early_stopping=False,random_state=181).fit(a,labels)
        add(key,est.predict(z))
        if key=='tree1450':
            export_tree(est)
            add('tree_mask1250',est.predict(arrays(1250,'full')[1]))
    b,choices=choose(out,d2)
    save(choices,'third_choices.csv.gz')
    save(b,'third_branches.csv.gz')
if __name__=='__main__':main(sys.argv[1] if len(sys.argv)>1 else None)
