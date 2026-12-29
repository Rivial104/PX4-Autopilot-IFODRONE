from common import *
SL=dict(REAL,slope=2.5)
CASES=[c('c0_ziemia2.5st_MANTHR008',dict(AIR,**CX),model=SL,profile=GND),c('c1_ziemia2.5st_MANTHR013',RECO,model=SL,profile=GND),c('c2_ziemia_plyta_008',dict(BOARD,**CX),model=SL,profile=GND),
 c('c3_hard_reco',RECO,model=HARD,profile=KICK),c('c4_hard_plyta',dict(BOARD,**CX),model=HARD,profile=KICK),c('c5_hard_reco_bezCM',RECO,model=HARD,profile=KICK,IFO_EDF_CM_MAX=.3)]
