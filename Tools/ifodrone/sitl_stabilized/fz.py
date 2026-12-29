# błąd siły pionowej podczas yaw: a_z rzeczywiste (IMU) - a_z wynikające z żądanego Fz (skala dopasowana przy coax=0)
import os,json,glob,numpy as np,sys
from pyulog import ULog
for n in sys.argv[1:]:
    D=os.environ.get('IFO_SITL_OUT','/tmp/ifo_sitl')+'/runs/'+n;M=json.load(open(D+'/meta.json'));u=ULog(glob.glob(D+'/log/**/*.ulg',recursive=True)[0]);g=lambda x:next(d.data for d in u.data_list if d.name==x and d.multi_id==0);s=lambda d:d['timestamp']*1e-6-M['t_arm']
    a=g('vehicle_acceleration');m=g('actuator_motors');th=g('vehicle_thrust_setpoint');l=g('vehicle_local_position')
    t=np.arange(M['profile']['takeoff']+5,M['profile']['land']-.5,.05);h=-np.interp(t,s(l),l['z']);az=-np.interp(t,s(a),np.convolve(a['xyz[2]'],np.ones(3)/3,'same'));F=-np.interp(t-.15,s(th),th['xyz[2]'])
    cx=np.interp(t-.1,s(m),np.nan_to_num(np.maximum(m['control[0]'],m['control[1]'])));fly=h>.4;q=fly&(cx<.03);y=fly&(cx>.25)
    A=np.stack([F[q],F[q]**2],1);k=np.linalg.lstsq(A,az[q],rcond=None)[0];e=az-(k[0]*F+k[1]*F*F)
    print(f"{n:32s} n0={q.sum():4d} ny={y.sum():3d} coax sr {cx[y].mean() if y.any() else 0:.2f} | brak ciągu przy yaw {e[y].mean() if y.any() else float('nan'):+.2f} m/s2 (najgorzej {e[y].min() if y.any() else float('nan'):+.2f}) | szum bez yaw {e[q].std():.2f}")
