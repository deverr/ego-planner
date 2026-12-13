"""Render an illustrative quadrotor on an archived XY track with Blender 4.3."""
import bpy as b
import csv,gzip,math,sys
from math import pi,sin,cos
from mathutils import Vector
from pathlib import Path
here=Path(__file__).resolve().parent
out=here/'build'
out.mkdir(exist_ok=True)
def rows(name):
    with gzip.open(here.parent/'course/results/confirm'/('matched_'+name+'.csv.gz'),'rt') as f:
        for row in csv.DictReader(f):
            if row['seed']=='10471' and row['extra']=='50':
                yield row
g=next(r for r in rows('gates') if r['stage']=='2')
x0=10*float(g['speed'])
flight={int(r['ms']):(float(r['x'])-x0,float(r['y'])) for r in rows('trace') if r['rule']=='smooth_twice'}
frame=9780
x,y=flight[frame]
b.ops.wm.read_factory_settings(use_empty=True)
s=b.context.scene
s.render.engine='CYCLES'
s.cycles.samples=48 if '--draft' not in sys.argv else 4
s.cycles.max_bounces=4
s.cycles.use_denoising=False
s.render.resolution_x=1920
s.render.resolution_y=860
s.render.resolution_percentage=50 if '--draft' in sys.argv else 100
s.render.filepath=str(out/'frame.png')
s.world=b.data.worlds.new('Studio')
s.world.color=(.055,.09,.162)
s.view_settings.view_transform='AgX'
s.view_settings.look='AgX - Medium High Contrast'
def mat(name,col,metal=0,light=0):
    m=b.data.materials.new(name)
    m.use_nodes=True
    node=m.node_tree.nodes['Principled BSDF']
    node.inputs['Base Color'].default_value=(*col,1)
    node.inputs['Metallic'].default_value=metal
    node.inputs['Roughness'].default_value=.31
    if light:
        node.inputs['Emission Color'].default_value=(*col,1)
        node.inputs['Emission Strength'].default_value=light
    return m
floor=mat('Carbon',(.009,.019,.037),.03)
floor.node_tree.nodes['Principled BSDF'].inputs['Roughness'].default_value=.93
grid=mat('Grid',(.065,.14,.21),.15,.3)
metal=mat('Brushed steel',(.17,.25,.35),.82)
graphite=mat('Graphite',(.028,.05,.086),.65)
white=mat('Ceramic',(.74,.85,.93),.24)
black=mat('Lens',(.003,.009,.024),.48)
signal=mat('Amber',(1,.29,.032),.22,1.3)
amber=mat('Yellow',(1,.38,.03),.3)
aqua=mat('Signal',(.015,.93,.76),.16,3)
teal=mat('Trail',(.01,.54,.49),.15,1.4)
blue=mat('Sapphire',(.012,.19,.5),.34)
def finish(m,edge=0):
    o=b.context.object
    o.data.materials.append(m)
    if edge:
        mod=o.modifiers.new('Fillet','BEVEL')
        mod.width=edge
        mod.segments=3
    return o
def box(p,size,m,edge=0,angle=0):
    b.ops.mesh.primitive_cube_add(size=1,location=p)
    o=b.context.object
    o.dimensions=size
    b.ops.object.transform_apply(location=False,rotation=False,scale=True)
    o.rotation_euler.z=angle
    return finish(m,edge)
def cyl(p,r,h,m,e=0):
    b.ops.mesh.primitive_cylinder_add(vertices=96,radius=r,depth=h,location=p)
    return finish(m,e)
def line(points,r,m,closed=False):
    d=b.data.curves.new('Trace','CURVE')
    d.dimensions='3D'
    d.bevel_depth=r
    d.bevel_resolution=3
    spl=d.splines.new('POLY')
    spl.points.add(len(points)-1)
    for a,p in zip(spl.points,points):a.co=(*p,1)
    spl.use_cyclic_u=closed
    o=b.data.objects.new('Trace',d)
    s.collection.objects.link(o)
    d.materials.append(m)
def ring(p,r,m,thick=.0025):
    line([(p[0]+r*cos(i*pi/64),p[1]+r*sin(i*pi/64),p[2]) for i in range(128)],thick,m,True)
def aim(o,at):
    o.rotation_euler=(Vector(at)-o.location).to_track_quat('-Z','Y').to_euler()
box((0,0,-.045),(22,22,.08),floor)
for i in range(-18,19):
    for k in range(2):
        w=.004 if i%2==0 else .0014
        box((0,i/2,-.004) if k else (i/2,0,-.004),(20,w,.001) if k else (w,20,.001),grid)
for j in range(2):
    a=float(g['y'+str(j)])
    r=float(g['r'+str(j)])
    # Floor and pillar heights are for presentation. Collision tests are planar.
    cyl((0,a,.49),r,.98,graphite,.012)
    cyl((0,a,.45),r+.0005,.57,metal,.003)
    for z in [.15,.76,.90]:
        cyl((0,a,z),r+.001,.02,signal)
    for z in [.205,.66,.7,.965]:
        cyl((0,a,z),r+.001,.01,white)
    for i in range(20):
        u=i*pi/10
        box((r*cos(u),a+r*sin(u),.43),(.002,.006,.365),graphite,0,u)
    cyl((0,a,.985),r*.91,.02,metal,.005)
    cyl((0,a,1),r*.75,.012,graphite,.004)
    ring((0,a,1.008),r*.66,signal,.004)
    for i in range(8):
        u=i*pi/4
        cyl((.83*r*cos(u),a+.83*r*sin(u),.998),.009,.007,black)
    ring((0,a,.003),r+.33,amber,.0035)
    ring((0,a,.003),r+.06,metal)
for i in range(-8,9):
    box((0,i*.12,.001),(.012,.05,.002),white)
z=.57
line([(*flight[t],z) for t in range(8300,frame+1,10)],.009,aqua)
for t in range(frame+50,11600,60):
    line([(*flight[j],z) for j in range(t,t+40,10)],.005,teal)
for t in range(8300,11500,100):
    a,c=flight[t]
    cyl((a,c,.003),.009,.002,teal)
for i in range(4):
    u=pi/4+i*pi/2
    a=x+.209*cos(u)
    c=y+.209*sin(u)
    box(((x+a)/2,(y+c)/2,z),(.216,.036,.025),graphite,.005,u)
    box(((x+a)/2,(y+c)/2,z+.014),(.19,.016,.004),white,.001,u)
    cyl((a,c,z),.035,.042,graphite,.004)
    cyl((a,c,z+.024),.031,.009,teal)
    cyl((a,c,z+.034),.028,.017,metal,.002)
    for j in range(3):
        v=u+j*2*pi/3+.37*i
        box((a+.06*cos(v),c+.06*sin(v),z+.048),(.103,.022,.006),black,.003,v)
        box((a+.106*cos(v),c+.106*sin(v),z+.049),(.01,.021,.007),amber,.001,v)
    cyl((a,c,z+.053),.015,.014,white,.002)
    ring((a,c,z+.035),.117,white,.003)
    ring((a,c,z+.024),.117,graphite,.005)
box((x,y,z),(.235,.129,.076),graphite,.02)
box((x-.009,y,z+.04),(.196,.118,.051),white,.022)
box((x-.02,y,z+.064),(.113,.057,.012),graphite,.006)
for i in range(4):
    box((x-.05+i*.018,y,z+.071),(.007,.037,.002),aqua,.0005)
for side in [-1,1]:
    box((x,y+side*.065,z),(.117,.006,.013),aqua,.002)
    box((x+.081,y+side*.044,z+.05),(.04,.011,.015),blue,.002)
cyl((x+.116,y,z),.037,.024,black,.003).rotation_euler.y=pi/2
cyl((x+.131,y,z),.026,.008,blue).rotation_euler.y=pi/2
for p,power,size,color in [((-1,-2,4),210,3,(.72,.85,1)),((1,2,3),110,2,(.48,.8,1)),((-2,1,2),62,2,(.2,1,.92))]:
    b.ops.object.light_add(type='AREA',location=p)
    o=b.context.object
    o.data.energy=power
    o.data.size=size
    o.data.color=color
    aim(o,(0,.34,.45))
target=Vector((-1.02,.95,.50))
b.ops.object.camera_add(location=target+Vector((-3.2,-4,4.2)))
cam=b.context.object
s.camera=cam
cam.data.type='ORTHO'
cam.data.ortho_scale=4.9
aim(cam,target)
b.ops.render.render(write_still=True)
