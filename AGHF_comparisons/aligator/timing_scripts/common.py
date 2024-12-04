import os
import pandas as pd
import ipdb
import numpy as np
import aligator

from aligator_wrapper.grid_search import GridSearch


def custom_run_aligator(param_dict, N, N_to_fp_urdf, N_to_j_type, N_to_frame_names, N_to_robot_name, 
                        base_fp_folder, fn_folder, fp_folder_scenarios, timeout, max_workers_solve,
                        t_total, dt_int, th_fwd, max_workers_fwd, method_ivp):
    # 

    k_p = param_dict.get('k_p')
    k_v = param_dict.get('k_v')
    scenario_name = param_dict.get('scenario_name')
    weight_x = param_dict.get('weight_x')
    weight_u = param_dict.get('weight_u')
    weight_xf = param_dict.get('weight_xf')
    tol = param_dict.get('tol')
    mu_init = param_dict.get('mu_init')
    max_iters = param_dict.get('max_iters')
    dt_alig = param_dict.get('dt_alig')
    ic_name = param_dict.get('ic_name')


    fp_urdf = N_to_fp_urdf[N]
    j_type = N_to_j_type[N]
    frame_names = N_to_frame_names[N]
    robot_name = N_to_robot_name[N]
    
    fp_folder_store = os.path.join(base_fp_folder, fn_folder)
    
    gs = GridSearch(folder_scenarios=fp_folder_scenarios, fp_urdf=fp_urdf, timeout=timeout, 
                    max_workers_solve=max_workers_solve, scenario_names=[scenario_name], 
                    k_p_vec=[k_p], k_v_vec=[k_v], weight_u_vec=[weight_u], weight_x_vec=[weight_x], 
                    weight_xf_vec=[weight_xf], dt_vec=[dt_alig], t_total=t_total, 
                    frame_names=frame_names, fp_folder_store=fp_folder_store, robot_name=robot_name, 
                    dt_integration=dt_int, ths=[th_fwd], max_workers_fwd=max_workers_fwd, 
                    method_ivp=method_ivp, N=N, tol_vec=[tol], mu_init_vec=[mu_init], 
                    max_iters_vec=[max_iters], max_threads_aligator=1, 
                    verbose_level_aligator=aligator.VerboseLevel.QUIET, mode_init_guess=ic_name)

    gs.run_gs(using_pool=True)
    gs.run_fwd_sim_all([k_p], [k_v], parallel=True)
    gs.create_result_df()