# Odchyłka kursu, praca coax i wysokość między zdarzeniami przypadków cases_yaw
import sys,json,glob,numpy as np,os
from pyulog import ULog
H=os.environ.get('IFO_SITL_OUT','/tmp/ifo_sitl')
for n in sys.argv[1:]:
    D=f'{H}/runs/{n}'
    try: M=json.load(open(D+'/meta.json'))
    except Exception: print(n,'BRAK',open(D+'/out.txt').read()[-300:]);continue
    u=ULog(sorted(glob.glob(D+'/log/**/*.ulg',recursive=True))[-1]);g=lambda n:next((d.data for d in u.data_list if d.name==n and d.multi_id==0),None);s=lambda d:d['timestamp']*1e-6-M['t_arm']
    a=g('vehicle_attitude_groundtruth');a=a if a is not None else g('vehicle_attitude');q=[a['q[%d]'%i] for i in range(4)];t=s(a)
    y=np.degrees(np.unwrap(np.arctan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))));r=np.degrees(np.arctan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]**2+q[2]**2)));p=np.degrees(np.arcsin(np.clip(2*(q[0]*q[2]-q[3]*q[1]),-1,1)))
    mo=g('actuator_motors');tm=s(mo);c=np.nan_to_num(np.maximum(mo['control[0]'],mo['control[1]']))
    ev=[(m[0]-M['t_arm'],m[1],m[-1]) for m in M['marks']];ed=[e[0] for e in ev]+[M['profile']['land']];I=lambda x:np.interp(x,t,y)
    o=[f"{n:26s}",'WYWROTKA' if M['flip'] else 'ok']
    for i,e in enumerate(ev):
        k=(t>e[0])&(t<ed[i+1]);w=(tm>e[0])&(tm<ed[i+1])
        o.append('%s %g: kurs max %.0f, koniec %+.0f deg, coax max %.2f'%(e[1],e[2],np.abs(y[k]-I(e[0])).max(),I(ed[i+1]-.05)-I(e[0]),c[w].max()))
    k=(t>5)&(t<ed[-1]);o.append('przechył max %.1f'%max(np.abs(r[k]).max(),np.abs(p[k]).max()));print(' | '.join(o))
