"""Compile the previously frozen full prediction model without re-fitting."""
from pathlib import Path
import json
here=Path(__file__).resolve().parent
models=json.loads((here/'results/models.json').read_text())
with (here/'build/coeff.inc').open('w') as f:
    for arm,bank in models.items():
        p=bank['full']
        w=[x/s for x,s in zip(p['weights'],p['sd'])]
        b=p['intercept']-sum(x*m for x,m in zip(w,p['mu']))
        f.write('if(arm=="%s"){\n'%arm)
        f.write('constexpr double w[]={'+','.join(format(x,'.17g') for x in w)+'};\n')
        f.write('if(i!=sizeof(w)/sizeof(w[0]))throw std::logic_error("feature count");\n')
        f.write('return std::inner_product(x,x+i,w,%.17g);}\n'%b)
