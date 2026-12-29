#!/usr/bin/env python3
"""Jeden przypadek SITL w Stabilized: case.py <instancja> <plik.json>. Osobna partycja gz, katalog runs/<nazwa>."""
import sys,json,os,subprocess,time,signal,shutil,math,re
import xml.etree.ElementTree as E
R=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../..'));B=R+'/build/px4_sitl_default';H=os.environ.get('IFO_SITL_OUT','/tmp/ifo_sitl')
N=int(sys.argv[1]);C=json.load(open(sys.argv[2]));name=C['name'];D=f'{H}/runs/{name}'
shutil.rmtree(D,ignore_errors=True);os.makedirs(D)
# --- model
M=C.get('model',{});t=E.parse(R+'/Tools/simulation/gz/models/ifodrone/model.sdf');m=t.getroot().find('model')
for l in m.findall('link'):
    for v in l.findall('visual'): l.remove(v)
    for s in l.findall('sensor'):
        if s.get('type') not in('imu','air_pressure','magnetometer','navsat'): l.remove(s)
b=[l for l in m.findall('link') if l.get('name')=='base_link'][0];I=b.find('inertial')
if 'mass' in M: I.find('mass').text=str(M['mass']-0.42)
if 'J' in M:
    i=I.find('inertia');i.find('ixx').text=i.find('iyy').text=str(M['J']);i.find('izz').text=str(M.get('Jz',M['J']*1.8))
if 'cg' in M:   # ENU: x przód, y lewo [m]; przelicz na kadłub, żeby CG całości było przesunięte o cg
    k=M.get('mass',3.22)/(M.get('mass',3.22)-0.42); p=I.find('pose')
    if p is None: p=E.SubElement(I,'pose')
    p.text='%f %f 0 0 0 0'%(M['cg'][0]*k,M['cg'][1]*k)
for p in m.findall('plugin'):
    n=p.find('motorNumber')
    if n is None: continue
    n=int(n.text);g='coax' if n<2 else 'side' if n<6 else 'bst'
    if g+'_k' in M: p.find('motorConstant').text=str(M[g+'_k'])
    if g+'_tau' in M: p.find('timeConstantUp').text=str(M[g+'_tau']);p.find('timeConstantDown').text=str(M[g+'_tau']*1.5)
    if g=='coax' and 'coax_m' in M: p.find('momentConstant').text=str(M['coax_m'])
    if p.find('jointName').text=='booster_0_joint' and 'bst_asym' in M: p.find('motorConstant').text=str(float(p.find('motorConstant').text)*(1+M['bst_asym']))
pp=m.find('pose')
w=E.fromstring('''<sdf version="1.9"><world name="w"><physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>250</real_time_update_rate></physics>
<gravity>0 0 -9.8</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field><atmosphere type="adiabatic"/>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>47.397971057728974</latitude_deg><longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation></spherical_coordinates>
<model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry></collision></link></model></world></sdf>''')
sl=math.radians(M.get('slope',0));w.find('.//normal').text='%f %f %f'%(math.sin(sl)*.8,math.sin(sl)*.6,math.cos(sl))
m.set('name','ifodrone_x');w.find('world').append(m);E.ElementTree(w).write(D+'/w.sdf')
sc=open(R+'/src/modules/simulation/gz_bridge/server.config').read()
sc=re.sub(r'<plugin[^>]*gz-sim-sensors-system.*?</plugin>','',sc,flags=re.S);sc=re.sub(r'<plugin[^>]*lib(Optical|Gst)[^>]*/>','',sc);open(D+'/server.config','w').write(sc)
env=dict(os.environ,GZ_PARTITION='ifo_'+name,GZ_IP='127.0.0.1',GZ_SIM_SERVER_CONFIG_PATH=D+'/server.config',GZ_SIM_RESOURCE_PATH=R+'/Tools/simulation/gz/models',GZ_SIM_SYSTEM_PLUGIN_PATH=B+'/src/modules/simulation/gz_plugins',HEADLESS='1',
 PX4_SYS_AUTOSTART='49000',PX4_GZ_STANDALONE='1',PX4_GZ_WORLD='w',PX4_GZ_MODEL_NAME='ifodrone_x',PX4_SIM_MODEL='gz_ifodrone')
os.environ['GZ_PARTITION']=env['GZ_PARTITION'];os.environ['GZ_IP']='127.0.0.1'
P=dict(COM_RC_IN_MODE=1,SDLOG_PROFILE=1,SDLOG_MODE=0,COM_DISARM_PRFLT=-1.0);P.update(C.get('params',{}))
for k,v in P.items(): env['PX4_PARAM_'+k]=str(v if isinstance(v,int) else (v+1e-6 if v>=0 else v-1e-6))
procs=[]
def stop():
    for p in reversed(procs):
        try: os.killpg(p.pid,signal.SIGTERM)
        except ProcessLookupError: pass
    time.sleep(1.5)
    for p in procs:
        if p.poll() is None:
            try: os.killpg(p.pid,signal.SIGKILL)
            except ProcessLookupError: pass
try:
    procs.append(subprocess.Popen(['gz','sim','-s','-r','--verbose','1',D+'/w.sdf'],env=env,stdout=open(D+'/gz.log','w'),stderr=subprocess.STDOUT,start_new_session=True))
    time.sleep(2)
    procs.append(subprocess.Popen([B+'/bin/px4','-d','-i',str(N),B+'/etc'],cwd=D,env=env,stdin=subprocess.DEVNULL,stdout=open(D+'/px4.log','w'),stderr=subprocess.STDOUT,start_new_session=True))
    from pymavlink import mavutil
    c=mavutil.mavlink_connection(f'udpin:127.0.0.1:{14540+N}',source_system=255)
    if not c.wait_heartbeat(timeout=30): raise SystemExit('brak heartbeat')
    from gz.transport13 import Node
    from gz.msgs10.entity_wrench_pb2 import EntityWrench
    node=Node();pub=node.advertise('/world/w/wrench',EntityWrench)
    def kick(tx,ty):  # impuls [Nms] w jednym kroku 4 ms, osie FRD
        w=EntityWrench();w.entity.name='ifodrone_x::base_link';w.entity.type=3;w.wrench.torque.x=tx/.004;w.wrench.torque.y=-ty/.004;pub.publish(w)
    pers=node.advertise('/world/w/wrench/persistent',EntityWrench)
    def ybias(tz):  # stały moment yaw [Nm, FRD], dodaje się do poprzednich
        w=EntityWrench();w.entity.name='ifodrone_x::base_link';w.entity.type=3;w.wrench.torque.z=-tz;pers.publish(w)
    S=dict(h=0.,vz=0.,armed=False,mode=None,t=None,r=0,p=0)
    def pump():
        while True:
            x=c.recv_match(blocking=False)
            if x is None: return
            q=x.get_type()
            if q=='LOCAL_POSITION_NED': S['h']=-x.z;S['vz']=-x.vz;S['t']=x.time_boot_ms/1e3
            elif q=='HEARTBEAT' and x.get_srcComponent()==1: S['armed']=bool(x.base_mode&128);S['mode']=x.custom_mode>>16&255
            elif q=='ATTITUDE': S['r'],S['p']=math.degrees(x.roll),math.degrees(x.pitch);S['ta']=x.time_boot_ms/1e3
    def send(thr,roll=0,pitch=0,yaw=0): c.mav.manual_control_send(N+1,int(pitch*1000),int(roll*1000),int(thr*1000),int(yaw*1000),0)
    def cmd(i,*a): c.mav.command_long_send(N+1,1,i,0,*(list(a)+[0]*(7-len(a))))
    for i in (30,32): cmd(511,i,20000)  # ATTITUDE, LOCAL_POSITION 50 Hz
    t0=time.time()
    while time.time()-t0<C.get('settle',9): pump();send(0);time.sleep(.05)
    while not(S['armed'] and S['mode']==7) and time.time()-t0<35:
        cmd(176,1,7)
        for _ in range(6): pump();send(0);time.sleep(.05)
        cmd(400,1)
        for _ in range(6): pump();send(0);time.sleep(.05)
    if not S['armed']: raise SystemExit('nie uzbrojony, mode %s'%S['mode'])
    ts=S['ta'];h0=S['h'];pr=C['profile'];ev=list(pr.get('events',[]));stick=[0,0,0];integ=0;last=ts;thr=0;mark=[];end=pr['end'];zs=0;flip=None
    hist=[]
    wall=time.time()
    while S['ta']-ts<end and time.time()-wall<end*1.6+10:
        pump();T=S['ta']-ts;dt=max(0,min(.2,S['ta']-last));last=S['ta'];h=S['h']-h0
        while ev and T>=ev[0][0]:
            e=ev.pop(0);mark.append([S['ta'],*e[1:]])
            if e[1]=='kick': kick(e[2],e[3])
            if e[1]=='stick': stick=e[2:]
            if e[1]=='ybias': ybias(e[2])
        tk,ld=pr['takeoff'],pr['land']
        if T<tk: thr=0
        elif T<ld:
            zs=min(pr.get('alt',2.0),zs+.8*dt); hist.append((T,h,S['vz'])); d=[x for x in hist if x[0]<=T-.2] or hist[:1]; _,hd,vd=d[-1]; hist=hist[-20:]   # pilot z opóźnieniem 0.2 s
            integ=max(-.35,min(.45,integ+.10*(zs-hd)*dt)); thr=max(.05,min(1,pr.get('base',.45)+integ+.10*(zs-hd)-.16*vd))
        else: thr=max(0,thr-.12*dt)
        if flip is None and max(abs(S['r']),abs(S['p']))>60: flip=round(T,2)
        send(thr,*stick);time.sleep(.045)
        if flip is not None and T>flip+1.5: break
    cmd(400,0,21196);time.sleep(1.2)
    rtf=(S['ta']-ts)/(time.time()-wall)
    json.dump(dict(t_arm=ts,flip=flip,marks=mark,rtf=rtf,profile=pr,case=C),open(D+'/meta.json','w'))
finally: stop()
