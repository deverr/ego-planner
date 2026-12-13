"""Measure ROS 1 transport and host scheduling on an isolated, loopback master."""
from pathlib import Path
import os,time,socket,sys,subprocess,math,csv,threading,random
from xmlrpc.client import ServerProxy

N=4600
def node(role,folder):
    import rospy
    from nav_msgs.msg import Odometry
    rospy.init_node('bench_'+role,anonymous=True,disable_signals=True)
    if role=='receiver':
        rows=[]
        def accept(m):
            rows.append((m.header.seq,time.monotonic_ns()))
        sub=rospy.Subscriber('/test/delayed',Odometry,accept,queue_size=1000,tcp_nodelay=True)
        (folder/'ready').touch()
        deadline=time.monotonic()+35
        while len(rows)<N and time.monotonic()<deadline:time.sleep(.01)
        with (folder/'arrival.csv').open('w') as f:csv.writer(f).writerows(rows)
        return
    pub=rospy.Publisher('/test/delayed',Odometry,queue_size=1000,tcp_nodelay=True)
    deadline=time.monotonic()+8
    while not pub.get_num_connections():
        if time.monotonic()>deadline:raise RuntimeError('subscriber connection')
        time.sleep(.01)
    rows=[]
    profile=folder.name
    rng=random.Random(int(os.environ.get('TRACE_SEED','675807')))
    bursts=[(rng.uniform(0,22),rng.uniform(.15,.47),rng.uniform(65,115)) for j in range(19)]
    start=time.monotonic_ns()+50000000
    due=start
    for i in range(N):
        t=i*.005
        stamp=start+i*5000000
        delay=0
        if profile=='slow':delay=52+39*math.sin(2*math.pi*t/5.3)+rng.uniform(-2,2)
        if profile=='burst':delay=18+max([v for a,w,v in bursts if a<=t<a+w] or [0])+rng.uniform(-3,3)
        due=max(due,stamp+round(delay*1e6))
        msg=Odometry()
        msg.header.stamp=rospy.Time.from_sec(stamp/1e9)
        msg.header.frame_id='bench'
        time.sleep(max(0,(due-time.monotonic_ns())/1e9))
        sent=time.monotonic_ns()
        pub.publish(msg)
        rows.append((i,stamp,due,sent))
    with (folder/'sent.csv').open('w') as f:csv.writer(f).writerows(rows)
    time.sleep(.4)

def collect(out):
    out.mkdir()
    with socket.socket() as s:
        s.bind(('127.0.0.1',0))
        port=s.getsockname()[1]
    os.environ.update(ROS_IP='127.0.0.1',ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOME=str(out/'ros'))
    os.environ.pop('ROS_HOSTNAME',None)
    master=subprocess.Popen(['rosmaster','--core','-p',str(port)])
    try:
        server=ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(200):
            try:
                if server.getPid('/bench')[2]==master.pid:break
            except OSError:pass
            time.sleep(.05)
        for name in ['direct','slow','burst']:
            folder=out/name
            folder.mkdir()
            recv=subprocess.Popen([sys.executable,__file__,'receiver',str(folder)])
            try:
                subprocess.run([sys.executable,__file__,'sender',str(folder)],check=True)
                assert recv.wait(timeout=15)==0
            finally:
                if recv.poll() is None:recv.terminate();recv.wait()
    finally:
        master.terminate();master.wait(timeout=10)
    with (out/'trace.csv').open('w') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(['profile','index','source_ns','due_ns','sent_ns','received_ns'])
        for name in ['direct','slow','burst']:
            def load(k):
                with (out/name/(k+'.csv')).open() as stream:return [list(map(int,r)) for r in csv.reader(stream)]
            send=load('sent')
            recv=load('arrival')
            assert len(send)==len(recv)==N and all(a[0]==b[0]+1 for a,b in zip(recv,send))
            for a,b in zip(send,recv):w.writerow([name,*a,b[1]])
if __name__=='__main__':
    if len(sys.argv)==2:collect(Path(sys.argv[1]).resolve())
    else:node(sys.argv[1],Path(sys.argv[2]))
