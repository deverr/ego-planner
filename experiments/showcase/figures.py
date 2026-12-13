"""Build the GitHub figures from tracked numeric logs. Run scene.py first."""
from pathlib import Path
from functools import lru_cache
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

root=Path(__file__).resolve().parent
data=root.parent/'course/results/confirm'
def read(name):
    return pd.read_csv(data/('matched_'+name))
def case(name):
    return read(name+'.csv.gz').query('seed==10471 and extra==50')
tr=case('trace')
gates=case('gates').sort_values('stage')
scores=case('episodes').set_index('rule')
assert len(gates)==3 and len(tr)==4800
teal='#00796E'
orange='#C2581F'
navy='#102C41'
gray='#50677B'
pale='#E0E9EF'
mint='#57F3D3'
cream='#FFB26B'
names=['minco','smooth_twice']
colors=[orange,teal]
@lru_cache(None)
def font(size,bold):
    return ImageFont.truetype('DejaVuSans'+('-Bold' if bold else '')+'.ttf',size)
def txt(d,x,y,s,size,ink=navy,bold=False,anchor='lm'):
    d.text((x,y),s,font=font(size,bold),fill=ink,anchor=anchor)

def cover():
    # The rendered frame is generated solely from the XY log and gate geometry.
    bg=Image.open(root/'build/frame.png').convert('RGB')
    assert bg.size==(1920,860)
    mask=Image.fromarray(np.tile(np.interp(np.arange(1920),[0,500,1120],[248,219,0]),(860,1)).astype('uint8'))
    page=Image.composite(Image.new('RGB',bg.size,'#08192D'),bg,mask)
    d=ImageDraw.Draw(page)
    txt(d,86,96,'SIMULATION   /   THREE-GATE REPLAY',30,mint,True)
    txt(d,80,245,'Clearing the',99,'white',True)
    txt(d,80,358,'third gate',99,'white',True)
    txt(d,86,484,'Map 10471    •    +50 ms feedback delay',34,'#C1D5E6')
    d.line((87,569,758,569),'#3C566D',2)
    for rule,label,xx,c in zip(names,['MINCO','Two corrections'],[86,456],[cream,mint]):
        txt(d,xx,636,label,34,'#E3EAF0')
        txt(d,xx,717,f"{1000*scores.loc[rule,'gap2']:+.2f} mm",48,c,True)
    txt(d,86,797,'Minimum clearance at gate 3',26,'#ACC5D8')
    page.save(root/'gate.jpg',quality=93,subsampling=0)

def replay():
    # Align the traces by longitudinal distance to each gate, not by flight time.
    frames=[]
    base=Image.new('RGB',(1440,630),'#F6F9FC')
    d=ImageDraw.Draw(base)
    txt(d,48,59,'Where does the vehicle touch a post?',44,navy,True)
    txt(d,48,121,'Map 10471    /    +50 ms    /    Vehicle center in each opening',27,gray)
    for x,k,c in [(926,'MINCO',orange),(1111,'Two corrections',teal)]:
        d.line((x,120,x+44,120),c,6)
        txt(d,x+53,120,k,25,c,True)
    traces=[]
    for j,r in enumerate(gates.itertuples()):
        x=46+j*462
        y=344
        txt(d,x,198,'GATE  0'+str(j+1),26,navy,True)
        txt(d,x+420,198,f'{r.width*1000:.1f} mm free',24,gray,False,'rm')
        (lo,rl),(hi,rh)=sorted([(r.y0,r.r0+.33),(r.y1,r.r1+.33)])
        mid=(lo+rl+hi-rh)/2
        xx=np.linspace(-.18,.18,421)
        yl=lo+np.sqrt(rl**2-xx**2)
        yh=hi-np.sqrt(rh**2-xx**2)
        def py(yy):return y-(yy-mid)*1320
        d.rectangle((x,y-104,x+420,y+104),'white')
        for t,b in [(yl,y+104),(yh,y-104)]:
            curve=list(zip(range(x,x+421),py(t).clip(y-104,y+104)))
            d.polygon([(x,b),*curve,(x+420,b)],fill='#D7E3EC')
            d.line(curve,'#93AFC2',2)
        for k in range(y-101,y+99,12):
            d.line((x+210,k,x+210,k+6),'#8CA1B1',2)
        for i,key in enumerate(names):
            z=tr[tr.rule==key]
            dx=z.x.to_numpy()-r.speed*(2+4*j)
            assert np.all(np.diff(dx)>0)
            yy=np.interp(xx,dx,z.y)
            pts=list(zip(range(x,x+421),py(yy)))
            assert np.max(abs(py(yy)-y))<104
            gap=min(np.hypot(xx,yy-lo).min()-rl,np.hypot(xx,yy-hi).min()-rh)
            exact=scores.loc[key,f'gap{j}']
            assert abs(gap-exact)<.00015
            traces.append((i,pts))
            d.line(pts,['#F4CCB3','#A0D9D3'][i],width=4)
            txt(d,x+104+i*212,502,f'{1000*exact:+.2f} mm',31,colors[i],True,'mm')
    txt(d,48,581,'Gray = contact zone after adding the 330 mm body radius. Values show minimum signed clearance.',25,gray)
    for n in range(0,421,7):
        im=base.copy()
        draw=ImageDraw.Draw(im)
        for i,pts in traces:
            if n:draw.line(pts[:n+1],colors[i],width=5)
            a,b=pts[n]
            draw.ellipse((a-9,b-9,a+9,b+9),colors[i],outline='white',width=2)
        frames.append(im.quantize(128,dither=Image.Dither.NONE))
    frames[-1].save(root/'crossings.gif',save_all=True,append_images=frames,
        loop=0,duration=[1650]+[50]*len(frames),optimize=True)
    if (root/'build').exists():frames[-1].save(root/'build/crossings.png')

def summary():
    s=read('summary.csv').query("split=='all'")
    f=read('effects.csv').query("split=='all' and test=='vs_minco' and rule=='smooth_twice' and extra=='mean'").iloc[0]
    page=Image.new('RGB',(1680,794),'#F6F9FC')
    d=ImageDraw.Draw(page)
    txt(d,62,73,'Safe completion and clearance on 486 new maps',54,navy,True)
    txt(d,64,145,'Three feedback delays per map    /    1,458 missions per method    /    12 seconds per mission',32,gray)
    txt(d,63,256,'Safe completion',35,navy,True)
    txt(d,870,256,'Mean minimum clearance',35,navy,True)
    for i,(key,c,label) in enumerate(zip(names,colors,['MINCO','Two corrections'])):
        sub=s[s.rule==key].sort_values('extra')
        assert list(sub.extra)==[0,50,100] and sub.maps.sum()==1458
        n=sub.safe.sum()
        assert n+sub.hits.sum()==1458
        y=343+157*i
        txt(d,65,y,label,31,navy,True)
        txt(d,760,y,f'{n} / 1,458',29,gray,False,'rm')
        d.rounded_rectangle((65,y+34,760,y+104),radius=7,fill=pale)
        d.rounded_rectangle((65,y+34,65+695*n/1458,y+104),radius=7,fill=c)
        txt(d,86,y+70,f'{n/1458:.2%}',34,'white',True)
    d.line((807,225,807,630),pale,3)
    for k in range(10,17,2):
        yp=563-(k-10)*40
        d.line((927,yp,1575,yp),pale,3)
        txt(d,906,yp,str(k),27,gray,False,'rm')
    txt(d,1598,256,'mm',28,gray,False,'rm')
    for i,(key,c) in enumerate(zip(names,colors)):
        sub=s[s.rule==key].sort_values('extra')
        pts=[(985+j*265,563-(v-10)*40) for j,v in enumerate(sub.gap_mm)]
        d.line(pts,c,6)
        for (x,y),r in zip(pts,sub.itertuples()):
            d.ellipse((x-10,y-10,x+10,y+10),c)
            txt(d,x,y+(32 if not i else -33),f'{r.gap_mm:.2f}',28,c,True,'mm')
            if not i:txt(d,x,621,f'+{r.extra} ms',28,gray,False,'mm')
    d.rectangle((0,686,1680,794),navy)
    txt(d,65,740,f'+{f.success_pp:.2f} percentage points',33,mint,True)
    txt(d,650,740,f'95% paired bootstrap interval    +{f.success_pp_lo:.2f} to +{f.success_pp_hi:.2f} points',31,'white')
    page.save(root/'validation.png')

if __name__=='__main__':
    replay()
    summary()
    cover()
