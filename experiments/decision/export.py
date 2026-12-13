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
if (here/'results/coefficients.json').exists():
    m=json.loads((here/'results/coefficients.json').read_text())['t1450']
    assert len(m['w'])==149
    (here/'build/ridge.inc').write_text('constexpr double intercept=%.17g;\nconstexpr double w[]={'%m['b']+','.join(format(v,'.17g') for v in m['w'])+'};\n')
if (here/'results/forest.json').exists():
    forest=json.loads((here/'results/forest.json').read_text())
    with open(here/'build/forest.inc','w') as f:
        f.write('struct Node {int feature; double threshold; int left,right,leaf; double value;};\n')
        f.write('static const Node trees[][29]={\n')
        for nodes in forest['trees']:
            assert len(nodes)<=29
            f.write('{'+','.join('{%d,%.17g,%d,%d,%d,%.17g}'%tuple(node) for node in nodes)+'},\n')
        f.write('};\n double loss=%.17g;\n'%forest['bias'])
