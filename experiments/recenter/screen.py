"""Run the screened planner only on the independent admissions cohort."""
from data import *
import os,subprocess,sys

def check(folder=None):
    calib=pd.read_csv(R/'calibration.csv').twice.to_numpy()
    assert len(calib)==120
    cut=np.sort(calib)[108]
    if folder:
        subprocess.run(['bash','collect.sh',folder,'7697','7936',str(cut)],check=True,
                       env=dict(os.environ,LIVE='screen'))
        def raw(k):
            return pd.concat([pd.read_csv(Path(folder)/i/(k+'.csv')) for i in 'ab'],ignore_index=True)
        save(raw('launches'),'launches.csv')
        save(raw('samples'),'screened.csv.gz')
    launch=pd.read_csv(R/'launches.csv')
    assert launch.seed.tolist()==list(range(7697,7937))
    assert launch.go.eq(launch.half>cut).all()
    y=pd.read_csv(R/'screened.csv.gz')
    assert set(y.rule)=={'twice'}
    allowed=launch.loc[launch.go>0,'seed']
    expected=pd.read_csv(R/'test_samples.csv.gz')
    expected=expected[expected.seed.isin(allowed)&(expected.rule=='twice')].reset_index(drop=True)
    assert len(y)==6*len(allowed)
    for col in ['us1','us2']:
        expected.pop(col); y.pop(col)
    pd.testing.assert_frame_equal(y,expected,atol=1e-10,rtol=1e-10)
    print('Verified preflight',cut,'mm.',len(allowed),'accepted maps,',len(y),'actual flights')
if __name__=='__main__':check(sys.argv[1] if len(sys.argv)>1 else None)
