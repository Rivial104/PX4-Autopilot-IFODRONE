from common import *
S3=SETS['s3_2.5_0.7_0.2_t6']
CASES=[c('f_real_s3_pelny',S3,profile=FULL),c('f_real_s3_t4_pelny',dict(S3,IFO_EDF_TRIM=.4),profile=FULL),c('f_real_s3_t5_pelny',dict(S3,IFO_EDF_TRIM=.5),profile=FULL),c('f_real_s3_ziemia',S3,model=dict(REAL,slope=2.5),profile=GND),c('f_real_s3_mocniejszy_booster',S3,model=dict(REAL,bst_k=2.0e-5),profile=FULL)]
