# batch.py: uruchamia równolegle listę przypadków z cases_<x>.py (zmienna CASES), potem ocena
import sys,json,os,subprocess,importlib
T=os.path.dirname(os.path.abspath(__file__));H=os.environ.get('IFO_SITL_OUT','/tmp/ifo_sitl');sys.path.insert(0,T);mod=importlib.import_module(sys.argv[1]);par=int(sys.argv[2]) if len(sys.argv)>2 else 6;off=int(sys.argv[3]) if len(sys.argv)>3 else 0
os.makedirs(H+'/runs',exist_ok=True);os.makedirs(H+'/json',exist_ok=True)
from concurrent.futures import ThreadPoolExecutor
import queue;q=queue.Queue();[q.put(off+i) for i in range(par)]
def run(c):
    j=f"{H}/json/{c['name']}.json";json.dump(c,open(j,'w'));n=q.get()
    try: r=subprocess.run([sys.executable,T+'/case.py',str(n),j],capture_output=True,text=True,timeout=130);t=r.stdout+r.stderr
    except subprocess.TimeoutExpired as e: t='TIMEOUT'
    finally: q.put(n)
    os.makedirs(f"{H}/runs/{c['name']}",exist_ok=True);open(f"{H}/runs/{c['name']}/out.txt",'w').write(t)
with ThreadPoolExecutor(par) as ex: list(ex.map(run,mod.CASES))
import ev
for c in mod.CASES: print(ev.ev(c['name']),flush=True)
