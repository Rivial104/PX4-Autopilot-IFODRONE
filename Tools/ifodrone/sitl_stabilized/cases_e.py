from common import *
S4=SETS['s4_2.5_1.0_0.2_t6']
CASES=[c('e_strong_'+n,SETS[n],model=STRONG,profile=KICK) for n in('s1_2.5_1.0_0.2_t4','s3_2.5_0.7_0.2_t6','s4_2.5_1.0_0.2_t6','s5_2.5_1.2_0.2_t5')]+[
 c('e_real_s4_pelny',S4,profile=FULL),c('e_real_s4_ziemia',S4,model=dict(REAL,slope=2.5),profile=GND)]
