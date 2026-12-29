# Parametry sterowania 1:1 z 4072 (przeliczone na SITL tylko PWM->omega i osie EDF), oraz stan płyty z logu 43 (19.12)
AIR=dict(CA_ROTOR0_CT=.6,CA_ROTOR1_CT=.6,CA_ROTOR0_KM=.4,CA_ROTOR1_KM=-.4,CA_ROTOR2_CT=.1,CA_ROTOR3_CT=.1,CA_ROTOR4_CT=.1,CA_ROTOR5_CT=.1,CA_ROTOR6_CT=.5,
 IFO_CX_TMF=0.0,IFO_BST_TMF=0.0,IFO_EDF_TRIM=.4,IFO_EDF_MIN=.2,IFO_EDF_CM_TH=.8,IFO_EDF_CM_MAX=.8,CA_R2_SLEW=.5,CA_R3_SLEW=.5,CA_R4_SLEW=.5,CA_R5_SLEW=.5,
 IFO_THR_HOVER=.45,MPC_THR_HOVER=.45,IFO_THR_MAX=.5,IFO_THR_MIN=.12,IFO_THR_XY_MAX=.064,IFO_COAX_EN=1,MPC_MANTHR_MIN=.08,
 MC_ROLL_P=2.5,MC_PITCH_P=2.5,MC_YAW_P=.48,MC_ROLLRATE_P=.7,MC_PITCHRATE_P=.7,MC_ROLLRATE_I=.4,MC_PITCHRATE_I=.4,MC_ROLLRATE_D=.0003,MC_PITCHRATE_D=.0003,
 MC_ROLLRATE_K=1.0,MC_PITCHRATE_K=1.0,MC_YAWRATE_P=.22,MC_YAWRATE_I=.01,
 # PWM: omega=1000*(esc)^0.83; boczne MIN 1020, booster MIN7 1200, coax MIN 1020
 SIM_GZ_EC_MIN1=40,SIM_GZ_EC_MIN2=40,SIM_GZ_EC_MIN3=40,SIM_GZ_EC_MIN4=40,SIM_GZ_EC_MIN5=40,SIM_GZ_EC_MIN6=40,SIM_GZ_EC_MIN7=263)
BOARD=dict(AIR,IFO_EDF_TRIM=.2,IFO_EDF_MIN=.1,MC_ROLL_P=4.,MC_PITCH_P=4.,MC_ROLLRATE_P=.8,MC_PITCHRATE_P=.8,MC_ROLLRATE_I=.2,MC_PITCHRATE_I=.2,MC_ROLLRATE_D=.0008,MC_PITCHRATE_D=.008,
 MC_ROLLRATE_K=1.635,MC_PITCHRATE_K=1.12,IFO_THR_HOVER=.5-1e-4,MPC_THR_HOVER=.5-1e-4,SIM_GZ_EC_MIN7=148)
# Model zblizony do realu: 6 kg, zawis = komenda boostera ~0.9 (jak 02.12), J 0.45, EDF boczny 12 N, realne opoznienia EDF
REAL=dict(mass=6.0,J=.45,cg=[-.004,.002],bst_k=1.69e-5,side_k=1.2e-5,bst_tau=.1,side_tau=.1,coax_tau=.05,bst_asym=-.03)
FULL=dict(end=44,takeoff=5,land=39,alt=1.5,base=.40,events=[[18,'kick',.25,0],[23,'kick',0,.25],[28,'stick',0,0,.5],[30,'stick',0,0,0],[33.5,'stick',.5,0,0],[35.5,'stick',0,0,0]])
def c(name,params,model=REAL,profile=FULL,**k): return dict(name=name,params={**params,**k},model=model,profile=profile)
CX=dict(CA_ROTOR0_CT=.24,CA_ROTOR1_CT=.24,CA_ROTOR0_KM=1.-1e-4,CA_ROTOR1_KM=-1.+1e-4)
RECO=dict(AIR,**CX,MPC_MANTHR_MIN=.13)
GND=dict(end=35,takeoff=12,land=31,alt=1.5,base=.40,events=[[23,'kick',.25,0],[27,'kick',0,.25]])
HARD=dict(REAL,side_k=6e-6,cg=[-.010,.006],J=.6)
KICK=dict(end=32,takeoff=4,land=29,alt=1.5,base=.40,events=[[15,'kick',.4,0],[20,'kick',0,.4],[25,'kick',-.3,.3]])
STRONG=dict(REAL,side_k=2.0e-5,J=.3,cg=[.004,-.004])
def G(p,rp,i,tr,mn=.2,**k): return dict(RECO,MC_ROLL_P=p,MC_PITCH_P=p,MC_ROLLRATE_P=rp,MC_PITCHRATE_P=rp,MC_ROLLRATE_I=i,MC_PITCHRATE_I=i,IFO_EDF_TRIM=tr,IFO_EDF_MIN=mn,**k)
SETS={'s1_2.5_1.0_0.2_t4':G(2.5,1.0+1e-4,.2+1e-4,.4),'s2_2.5_0.7_0.4_t6':G(2.5,.7,.4,.6),'s3_2.5_0.7_0.2_t6':G(2.5,.7,.2+1e-4,.6),'s4_2.5_1.0_0.2_t6':G(2.5,1.0+1e-4,.2+1e-4,.6),'s5_2.5_1.2_0.2_t5':G(2.5,1.2,.2+1e-4,.5),'s6_1.8_1.0_0.2_t6':G(1.8,1.0+1e-4,.2+1e-4,.6)}
