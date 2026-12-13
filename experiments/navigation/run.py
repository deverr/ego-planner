#!/usr/bin/env python3
"""Run the preset-waypoint EGO pipeline on a private local ROS 1 master."""
import argparse, csv, json, math, os, shlex, signal, socket, subprocess, sys, time
from pathlib import Path
from xmlrpc.client import ServerProxy

EXP = Path(__file__).resolve().parents[1]
ap = argparse.ArgumentParser()
ap.add_argument('out', type=Path)
ap.add_argument('--mode', default='raw')
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--delay', type=int, default=50)
ap.add_argument('--jitter', type=int, default=25)
ap.add_argument('--jseed', type=int, default=401)
ap.add_argument('--speed', type=float, default=4.)
ap.add_argument('--fill', type=float, default=.12)
ap.add_argument('--timeout', type=float, default=90.)
ap.add_argument('--bin', type=Path, help='directory of standalone executables, including so3_control')
a = ap.parse_args()
out = a.out.resolve()
out.mkdir(parents=True, exist_ok=False)
with socket.socket() as sock:
    sock.bind(('127.0.0.1',0))
    port = sock.getsockname()[1]
os.environ.pop('ROS_HOSTNAME',None)
os.environ.pop('ROS_NAMESPACE',None)
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d'%port, ROS_IP='127.0.0.1',
                  ROS_HOME=str(out/'ros_home'))
import roslaunch, rospy, roslib.packages
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.point_cloud2 import read_points
cfg = roslaunch.config.ROSLaunchConfig()
args = ['control_only:=true','seed:=%d'%a.seed, 'max_vel:=%s'%a.speed, 'fill:=%s'%a.fill,
        'age_compensation:='+a.mode, 'odom_delay_ms:=%d'%a.delay, 'odom_jitter_ms:=%d'%a.jitter,
        'jitter_seed:=%d'%a.jseed]
roslaunch.xmlloader.XmlLoader().load(str(EXP/'launch/exp.launch'),cfg,argv=args,verbose=False)
nodes = {n.name:n for n in cfg.nodes}
jobs = {}
def spawn(name,cmd):
    with (out/(name+'.log')).open('w') as f:
        jobs[name] = subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)

def launch(name):
    n = nodes[name]
    if n.type=='delay_node.py':
        cmd = [sys.executable,str(EXP/n.type)]+shlex.split(n.args)
    elif a.bin:
        cmd = [str(a.bin.resolve()/name)]
    else:
        cmd = [roslib.packages.find_node(n.package,n.type)[0]]+shlex.split(n.args)
    spawn(name,cmd+['__name:='+name]+[x+':='+y for x,y in n.remap_args])

def check():
    for name,p in jobs.items():
        if p.poll() is not None:
            raise RuntimeError('%s exited %s, see %s.log'%(name,p.returncode,name))

def until(test,seconds):
    deadline = time.monotonic()+seconds
    while not test():
        check()
        if time.monotonic()>deadline:
            raise RuntimeError('timeout waiting for ROS topic readiness in '+str(out))
        time.sleep(.05)
def xyz(p):
    return p.x,p.y,p.z
odom,cmd,age,cloud,world,delayed = [],[],[],[],[],[]
def state(m):
    odom.append((m.header.stamp.to_sec(),*xyz(m.pose.pose.position),*xyz(m.twist.twist.linear)))
def command(m):
    cmd.append((m.header.stamp.to_sec(),*xyz(m.position),*xyz(m.velocity),m.trajectory_id))
def now():
    return rospy.Time.now().to_sec()
def getmap(m):
    if not world and m.width:
        world.append(m)
def save(name,header,rows):
    with (out/(name+'.csv')).open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(header.split())
        w.writerows(rows)
def active():
    return any(x[1]>0 for x in cloud)
def main():
    spawn('master',['rosmaster','--core','-p',str(port)])
    master=ServerProxy(os.environ['ROS_MASTER_URI'])
    def ready():
        try:
            return master.getPid('/runner')[2]==jobs['master'].pid
        except OSError:
            return False
    until(ready,10)
    for key,p in cfg.params.items():
        assert master.setParam('/runner',key.strip(),p.value)[0]==1
    rospy.init_node('nav_logger',disable_signals=True)
    subs=[
        rospy.Subscriber('/visual_slam/odom',Odometry,state),
        rospy.Subscriber('/delayed/odom',Odometry,lambda m:delayed.append((now(),m.header.stamp.to_sec()))),
        rospy.Subscriber('/planning/pos_cmd',PositionCommand,command),
        rospy.Subscriber('/so3_control/input_age_ms',Float64,lambda m:age.append((now(),m.data))),
        rospy.Subscriber('/delayed/cloud',PointCloud2,lambda m:cloud.append((now(),m.width*m.height))),
        rospy.Subscriber('/map_generator/global_cloud',PointCloud2,getmap,buff_size=2**24)]
    for n in ['cloud_delay','odom_delay','so3_control','traj_server','pcl_render_node',
              'quadrotor_simulator_so3','mockamap_node']:
        launch(n)
    until(lambda: world and len(odom)>150 and delayed,18)
    time.sleep(.5)
    launch('ego_planner_node')
    until(lambda: cmd,18)
    t0=time.monotonic()
    end=None
    report=0
    while time.monotonic()-t0<a.timeout:
        check()
        dt=time.monotonic()-t0
        p=odom[-1]
        if dt>=report:
            print(out.name,round(dt),*[round(x,2) for x in p[1:4]],'traj',cmd[-1][-1],
                  'cloud',len(cloud),'age',len(age),flush=True)
            report+=5
        if not all(map(math.isfinite,p)) or max(map(abs,p[1:4]))>40:
            return 'diverged'
        if dt>10 and math.dist(p[1:4],(-15,0,1))<.5 and math.hypot(*p[4:])<.3 and math.dist(cmd[-1][1:4],(-15,0,1))<.1:
            end=end or time.monotonic()
            if time.monotonic()-end>=1:
                return 'settled'
        else:
            end=None
        time.sleep(.05)
    return 'timeout'
status='error'
try:
    status=main()
finally:
    if rospy.core.is_initialized():
        rospy.signal_shutdown('done')
    for p in reversed(list(jobs.values())):
        if p.poll() is None:
            p.terminate()
    for p in jobs.values():
        try:
            p.wait(2)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    save('truth','stamp x y z vx vy vz',odom)
    save('command','stamp x y z vx vy vz id',cmd)
    save('age','receive age_ms',age)
    save('cloud','receive points',cloud)
    save('relay','receive source',delayed)
    if world:
        save('map','x y z',read_points(world[0],field_names=['x','y','z'],skip_nans=True))
    (out/'meta.json').write_text(json.dumps(dict(args=args,status=status,cloud=active(),
        standalone=bool(a.bin)),indent=2))
    print(out.name,status,flush=True)
