# add success rates to data produces by 1_5_link_lower_half_x_xf_u_tune.py


import os
from post_process import post_process_success

FP_INPUT_CSV = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage_csv/data_1_5_link_uncontrained_lower_half_plane_croco_gs_x_xf_u.csv"
FP_OUTPUT_CSV = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage_csv/data_1_5_link_uncontrained_lower_half_plane_croco_gs_x_xf_u_SUCCESS.csv"
THS = [0.05, 0.1]

post_process_success(FP_INPUT_CSV, THS, FP_OUTPUT_CSV)

"""
p  k        k_controller                                                                       
5  100.0    0.0  
"""