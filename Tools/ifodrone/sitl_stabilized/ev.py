import sys,json,glob,numpy as np,os
from pyulog import ULog
H=os.environ.get('IFO_SITL_OUT','/tmp/ifo_sitl')
def ev(name):
    D=f'{H}/runs/{name}'
    try: M=json.load(open(D+'/meta.json'))
    except Exception: return f'{name:34s} BRAK ('+(open(D+'/out.txt').read()[-160:].replace('\n',' ') if os.path.exists(D+'/out.txt') else '')+')'
    fs=sorted(glob.glob(D+'/log/**/*.ulg',recursive=True));u=ULog(fs[-1])
    g=lambda n:next((d.data for d in u.data_list if d.name==n and d.multi_id==0),None)
    s=lambda d:d['timestamp'].astype(float)*1e-6-M['t_arm']
    a=g('vehicle_attitude_groundtruth') or g('vehicle_attitude');q=[a['q[%d]'%i] for i in range(4)];ta=s(a)
    r=np.degrees(np.arctan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]**2+q[2]**2)));p=np.degrees(np.arcsin(np.clip(2*(q[0]*q[2]-q[3]*q[1]),-1,1)));y=np.degrees(np.unwrap(np.arctan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))))
    lp=g('vehicle_local_position_groundtruth') or g('vehicle_local_position');tl=s(lp);z=-lp['z'];z=z-np.interp(1,tl,z)
    rc=g('rate_ctrl_status');mo=g('actuator_motors');sv=g('actuator_servos');ld=g('vehicle_land_detected');P=M['profile'];tk=P['takeoff'];tm=s(mo)
    W=lambda t,x,a_,b_:x[(t>a_)&(t<b_)] if ((t>a_)&(t<b_)).any() else np.array([np.nan])
    end=M['flip'] or P['land'];evs=[(m[0]-M['t_arm'],*m[1:]) for m in M['marks']]
    o=[f"{name:34s} {'WYWROTKA %.1fs'%M['flip'] if M['flip'] else 'ok':14s} rtf{M['rtf']:.2f}"]
    o.append('I_ziemia %.2f/%.2f'%tuple(np.abs(W(s(rc),rc[k],tk-.5,tk)).max() for k in('rollspeed_integ','pitchspeed_integ')))
    ld1=W(s(ld),ld['landed'].astype(float),tk-1.5,tk);o.append('landed%d'%np.nanmax(np.r_[ld1,np.interp(tk-.2,s(ld),ld['landed'])]))
    lift=tl[(tl>tk)&(z>.10)];lift=lift[0] if len(lift) else np.nan
    o.append('start max %.1f°'%max(np.abs(W(ta,r,lift,lift+4)).max(),np.abs(W(ta,p,lift,lift+4)).max()) if lift==lift else 'nie wzleciał')
    first=evs[0][0] if evs else end
    if lift==lift and first>lift+4: o.append('zawis std %.2f/%.2f max %.1f'%(W(ta,r,lift+4,first).std(),W(ta,p,lift+4,first).std(),max(np.abs(W(ta,r,lift+4,first)).max(),np.abs(W(ta,p,lift+4,first)).max())))
    for i,e in enumerate(evs):
        if e[0]>end: break
        nx=evs[i+1][0] if i+1<len(evs) else P['land']
        mx=max(np.abs(W(ta,r,e[0],nx)).max(),np.abs(W(ta,p,e[0],nx)).max());t2=ta[(ta>e[0])&(ta<nx)];big=np.maximum(np.abs(np.interp(t2,ta,r)),np.abs(np.interp(t2,ta,p)))>3
        if e[1]=='kick': o.append('kick max %.0f° <3° po %.1fs'%(mx,(t2[big][-1]-e[0]) if big.any() else 0))
        elif any(e[2:]): o.append('drążek%s max %.0f° dz%+.2f yaw%+.0f'%(tuple(e[2:]),mx,W(tl,z,e[0],nx).min()-np.interp(e[0],tl,z),np.interp(nx,ta,y)-np.interp(e[0],ta,y)))
    S=np.stack([sv['control[%d]'%i] for i in range(4)],1);k=(s(sv)>lift)&(s(sv)<end);
    if k.any(): o.append('serwa sat %.0f%%'%(100*(np.abs(S[k]).max(1)>.98).mean()))
    k=(tm>lift+2)&(tm<end)
    if k.any(): o.append('bst %.2f (min %.2f) cx %.2f EDF %.2f'%(np.nanmedian(mo['control[6]'][k]),np.nanmin(mo['control[6]'][k]),np.nanmax(np.nan_to_num(np.maximum(mo['control[0]'],mo['control[1]'])[k])),max(np.nanmax(mo['control[%d]'%i][k]) for i in(2,3,4,5))))
    return ' | '.join(o)
if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(8) as ex: [print(x) for x in ex.map(ev,sys.argv[1:])]
