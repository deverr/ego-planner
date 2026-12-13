from pathlib import Path
import json
import pandas as pd
import numpy as np
from margin import required_extra_m,margin
from analyze import out,load
from fresh import families

base=load('paired',1,400)
np.testing.assert_allclose(base.query("arm=='raw' and profile=='zero'").actual,
                           base.query("arm=='kf10' and profile=='zero'").actual)
assert np.allclose(base.plan,.90,atol=1e-6)
assert len(pd.read_csv(out/'effects.csv'))==48
models=json.loads((out/'robust_models.json').read_text())
frames=pd.concat([load(f,501,700).assign(family=f) for f in families],ignore_index=True)
fore=pd.read_csv(out/'robust_forecasts.csv')
assert len(fore)==9600
for arm,models_arm in models.items():
    for rule,m in models_arm.items():
        for mask in [frames.seed<=600,frames.seed>600]:
            rows=frames[(frames.arm==arm)&mask]
            assert rows.groupby('seed').size().eq(48).all()
            keep=['profile','speed']+[k+str(i) for i in range(5) for k in 'ab']
            b=margin(m,rows[keep])
            assert (b>=0).all() and np.isfinite(b).all()
            if rows.seed.max()<=600:
                assert (rows.loss-b).groupby(rows.seed).max().le(1e-10).sum()>=96
            else:
                np.testing.assert_allclose(fore.loc[fore.arm==arm,rule],b,atol=1.e-7)
    # Compare API and batch answers. Resolve a transverse example with n=(0,1).
    a=np.array([1.,.8,.4,-.2,-.4])
    sample=dict(profile=['fixed50'],speed=[3.])
    for i,v in enumerate(a):
        sample['a'+str(i)]=[v];sample['b'+str(i)]=[v*abs(v)]
    value=required_extra_m(arm,'fixed50',[3.,0],[0.,1.],np.column_stack([a*0,a]))
    assert np.isclose(value,margin(models_arm['envelope'],sample)[0])
    print(arm,'example extra m',value)
print('Pairing, map geometry, calibration groups, held-out predictions and API checks passed')
