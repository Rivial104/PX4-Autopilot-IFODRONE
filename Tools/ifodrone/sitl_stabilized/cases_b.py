from common import *
Y=dict(FULL,end=36,land=31,events=[[17,'stick',0,0,.5],[19,'stick',0,0,0],[23,'stick',0,0,-1.],[24.5,'stick',0,0,0]])
def y(n,ct,km,**k): return c(n,AIR,profile=Y,CA_ROTOR0_CT=ct,CA_ROTOR1_CT=ct,CA_ROTOR0_KM=km,CA_ROTOR1_KM=-km,**k)
CASES=[y('b0_ct060_km040_teraz',.6,.4),y('b1_ct024_km100',.24,1.0-1e-4),y('b2_ct015_km160',.15,1.6),y('b3_ct020_km120_tmf08',.2,1.2,IFO_CX_TMF=.8),
 y('b4_ct024_km100_P011',.24,1.0-1e-4,MC_YAWRATE_P=.11),
 c('b5_ct024_km100_coax_x2',AIR,model=dict(REAL,coax_k=7.6e-5),profile=Y,CA_ROTOR0_CT=.24,CA_ROTOR1_CT=.24,CA_ROTOR0_KM=1.-1e-4,CA_ROTOR1_KM=-1.+1e-4)]
