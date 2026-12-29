# Trzymanie yaw przez coax, parametry 4072 od 29.12. Drążek yaw 0.001 zamiast 0: na realu środek to 1.4e-07, nie 0.
# Ocena: python3 evyaw.py <przypadki>
from common import *
R4072=dict(AIR,CA_ROTOR0_CT=.15,CA_ROTOR1_CT=.15,CA_ROTOR0_KM=1.6,CA_ROTOR1_KM=-1.6,MPC_MANTHR_MIN=.13,IFO_EDF_TRIM=.6,
 MC_ROLLRATE_I=.2+1e-4,MC_PITCHRATE_I=.2+1e-4,MC_YAW_P=1.0-1e-4,MC_YAWRATE_P=.4,MC_YAWRATE_I=.1)
HOLD=dict(end=26,takeoff=2,land=24.5,alt=1.2,base=.40,events=[[2.1,'stick',0,0,.001],[9,'ybias',.1],[17,'ybias',.1]])
STICK=dict(end=28,takeoff=2,land=26.5,alt=1.5,base=.40,events=[[2.1,'stick',0,0,.001],[8,'ybias',.1],[14,'stick',0,0,1.],[17,'stick',0,0,.001],[20.5,'stick',0,0,-1.],[23.5,'stick',0,0,.001]])
CASES=[c('yaw_%s_coax_x%s'%(n,m),R4072,profile=p,model=dict(REAL,coax_k=3.8e-5*float(m),coax_tau=.1)) for n,p in(('trzymanie',HOLD),('pelny_drazek',STICK)) for m in('0.5','1','2')]
