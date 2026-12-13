"""Additional maps. Split geometric recovery and timing effects explicitly."""
from evaluate import *

if __name__=='__main__':
    maps,s=inputs('rescue',sys.argv[1] if len(sys.argv)>1 else None)
    b,d=score(s,'rescue_')
    summary(b,d,maps,'rescue_')
    decisions=pd.read_csv(R/'rescue_choices.csv.gz')
    decisions=decisions.join(maps.set_index('seed').primary,on='seed')
    rows=[]
    for arm in arms:
        for suite,ps in suites.items():
            block=decisions[(decisions.arm==arm)&decisions.profile.isin(ps)&(decisions.budget==0)]
            for method,g in block.groupby('rule'):
                for part,h in [('original',g[g.primary>0]),('fallback',g[g.primary==0])]:
                    rows.append(dict(arm=arm,suite=suite,rule=method,part=part,n=len(h),
                                     **h[['fly','safe','touch','missing','brake','bypass']].sum().to_dict(),
                                     clearance_mm=h.clearance.mean()*1000))
    save(pd.DataFrame(rows),'rescue_split.csv')
