# Emit the frozen weights without a JSON dependency in the planner.
import json
from pathlib import Path
root=Path(__file__).resolve().parent
data=json.loads((root.parent/'clearance/results/robust_models.json').read_text())
with (root/'build/models.inc').open('w') as f:
    for arm in ('raw','kf10'):
        for rule in ('constant','speed_age','envelope_geo','envelope'):
            m=data[arm][rule]
            print('if(arm=="%s" && rule=="%s") {'%(arm,rule),file=f)
            if rule=='constant':
                print('return %.17g;'%(m['bias']+m['offset']),file=f)
            elif rule=='speed_age':
                print("return speed*h*.1+%.17g;"%m['offset'],file=f)
            else:
                print('double best=-1.e20;',file=f)
                for c in m['components']:
                    assert len(c['weight'])==(11 if rule=='envelope_geo' else 46)
                    print('{static const double w[]={'+','.join(map(repr,c['weight']))+'};',file=f)
                    print('best=std::max(best,std::inner_product(w,w+sizeof(w)/sizeof(double),x.begin(),%.17g));}'%c['bias'],file=f)
                print('return std::max(0.,best+%.17g);'%m['offset'],file=f)
            print('}',file=f)
