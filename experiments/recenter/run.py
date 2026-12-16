"""Launch on a separate ROS master. Results never overwrite a previous trial."""
import os,sys,subprocess,time,socket
from xmlrpc.client import ServerProxy
from pathlib import Path

root=Path(__file__).resolve().parent
out=Path(sys.argv[3]).resolve()
out.mkdir(parents=True,exist_ok=False)
with socket.socket() as s:
    s.bind(('127.0.0.1',0))
    port=s.getsockname()[1]
os.environ.pop('ROS_HOSTNAME',None)
os.environ.pop('ROS_NAMESPACE',None)
os.environ.update(ROS_HOME=str(out/'ros'),ROS_IP='127.0.0.1',ROS_MASTER_URI='http://127.0.0.1:%d'%port)
with (out/'master.log').open('w') as m,(out/'solver.log').open('w') as log:
    master=subprocess.Popen(['rosmaster','--core','-p',str(port)],stdout=m,stderr=m)
    try:
        server=ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(200):
            try:
                if server.getPid('/runner')[2]==master.pid: break
            except OSError: pass
            time.sleep(.05)
        else: raise RuntimeError('master did not start')
        subprocess.run([str(root/'build'/{'1':'live','screen':'screen','model':'model','prior':'prior','detect':'detect','ood':'ood','filt':'filt','oodfilt':'oodfilt','blend':'blend'}.get(os.getenv('LIVE'),'online')),*sys.argv[1:3],str(out),*sys.argv[4:]],stdout=log,check=True)
    finally:
        master.terminate()
        master.wait(timeout=10)
