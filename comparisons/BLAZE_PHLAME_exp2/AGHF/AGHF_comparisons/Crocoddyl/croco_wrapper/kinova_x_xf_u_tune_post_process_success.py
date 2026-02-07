
# add success columns to FP_INPUT_CSV

import os
from post_process import post_process_success


FP_INPUT_CSV = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage_csv/data_kinova_12_trails_croco_gs_x_xf_u.csv"
FP_OUTPUT_CSV = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage_csv/data_kinova_12_trails_croco_gs_x_xf_u_SUCCESS.csv"

THS = [0.05, 0.1]

post_process_success(FP_INPUT_CSV, THS, FP_OUTPUT_CSV)