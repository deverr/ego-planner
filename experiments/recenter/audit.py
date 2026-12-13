"""Independent Python replay of C++ model outputs and the paired metrics."""
import json
from fit import baseline_inputs,expanded,canonical
from data import *

def predict(bank,x):
    x=canonical(x)
    result=np.full(len(x),bank['offset'])
    for tree in bank['trees']:
        nodes=np.array(tree)
        idx=np.zeros(len(x),dtype=int)
        while True:
            rows=np.flatnonzero(nodes[idx,4]==0)
            if not len(rows):break
            fields=nodes[idx[rows]]
            right=x[rows,fields[:,0].astype(int)]>fields[:,1]
            idx[rows]=fields[np.arange(len(rows)),2+right].astype(int)
        result+=nodes[idx,5]
    if 'w' in bank:
        result=.3*result+.7*(expanded(x)@bank['w']+bank['intercept'])
    return result

def audit():
    m,r,d=read(False)
    out=json.loads((R/'models.json').read_text())
    z=d[d.rule=='twice']
    for i,u in enumerate(['first','second'],1):
        est=predict(out[u],z[X(i)].to_numpy())
        if i==2:est+=out['gain1']*z.a
        actual=z[f'bias{i}']
        delta=(est-actual).abs()
        print(u,'max output error in mm',delta.max())
        assert delta.max()<1e-7
        desired=(-est/out[f'gain{i}']).clip(-90 if i==1 else -100,90 if i==1 else 100)
        move=z.a if i==1 else z.b
        assert (move.abs()<=np.abs(desired)+1e-7).all() and (move*desired>=-1e-7).all()
        print('feasibility projection rate',((move-desired).abs()>1e-5).mean())
    # Reproduce all original discrete decisions and compare recorded reference gaps.
    all_actions=r[['seed','action']].drop_duplicates().merge(
        d[d.rule=='center'][K+X(1)+['g0','g1']],on='seed')
    rows=all_actions.merge(r,on=['seed','action'])
    x,_=baseline_inputs(all_actions,r,m)
    rows['pred']=1000*rows.gap-predict(out['discrete'],x)
    t=rows.groupby(K+['action'])[['pred','gap']].min().reset_index()
    for rule,col in [('fixed','gap'),('tree','pred'),('fasttree','pred')]:
        y=t[t.action<4] if rule=='fasttree' else t
        eps=1e-10 if col=='gap' else 1e-7
        best=y[y[col]>=y.groupby(K)[col].transform('max')-eps].groupby(K).action.min()
        observed=d[d.rule==rule].set_index(K).id.sort_index()
        assert len(best)==len(observed)
        print(rule,'different decisions',(best!=observed).sum())
        assert best.equals(observed)
    for rule in ['center','fixed','tree','fasttree']:
        y=d[d.rule==rule].rename(columns={'action':'unused','id':'action'})
        u=y.merge(r,on=['seed','action'])
        assert len(u)==2*len(y)
        assert np.max(np.abs(u.gap-np.where(u.side==0,u.ref0,u.ref1)))<1e-8
    # If no future move, same decisions must produce the same physical result.
    w=d.pivot(index=K,columns='rule',values=['a','b','g0','g1','cross_ms'])
    no_second=w['b','twice'].eq(0)
    for name in ['g0','g1','cross_ms']:
        assert np.allclose(w[name,'twice'][no_second],w[name,'once'][no_second])
    print('C++ parity passed on all test maps')

if __name__=='__main__':audit()
