"""
Grid search:
    1. For a single x0, xf and no initial trajectory
    2. Idem but with a pre-specified initial trajectory
    (1., 2.) but with obstacles

    Solve and store individiual partial results ( think of a way to continue if something crashes)
    Take all the inividual partial results and run the forward simulation in parallel


"""

import os
import math
from itertools import product

from scipy.io import loadmat
import numpy as np
from pebble import ProcessPool
import pandas as pd
import ipdb

from croco_wrapper.run_urdf import gen_init_guess_from_q_traj
from croco_wrapper.kinova_obstacles import create_callback_mp
from croco_wrapper.kinova_obstacles import run_single
from croco_wrapper.kinova_obstacles import get_fn_base

import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
sys.path.append("/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import cleanup_folder


class GridSearch:
    def __init__(self, folder_scenarios, fp_urdf, timeout, max_workers, scenario_names, k_cont_vec, weight_u_vec, 
                 weight_x_vec, weight_xf_vec, weight_obs_vec, alpha_log_vec, dt_vec, t_total, frame_names, fp_folder_store,
                 robot_name, dt_integration, ths):
        self.folder_scenarios = folder_scenarios
        self.fp_urdf = fp_urdf
        self.timeout = timeout
        self.max_workers = max_workers
        self.scenario_names = scenario_names
        self.k_cont_vec = k_cont_vec
        self.weight_u_vec = weight_u_vec
        self.weight_x_vec = weight_x_vec
        self.weight_xf_vec = weight_xf_vec
        self.weight_obs_vec = weight_obs_vec
        self.alpha_log_vec = alpha_log_vec
        self.dt_vec = dt_vec
        self.t_total = t_total
        self.frame_names = frame_names
        self.fp_folder_store = fp_folder_store
        self.robot_name = robot_name
        self.dt_integration = dt_integration
        self.t_eval_fwd = np.arange(0.0, t_total + self.dt_integration, self.dt_integration)
        self.ths = ths
        self.fp_cases = os.path.join(fp_folder_store, "cases_names.txt")
    
    def generate_scenario_name_dt_to_IT(self):
        scenario_name_dt_to_IT = {scenario_idx: {} for scenario_idx in self.scenario_names}
        for scenario_name in self.scenario_names:
            for dt in self.dt_vec:
                fp_mat = os.path.join(self.folder_scenarios, f"{scenario_name}.mat")
                data_scenario = loadmat(fp_mat)
                q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
                N = q_traj.shape[1]
                q_start = q_traj[0, :].reshape(N, 1)
                q_end = q_traj[-1, :].reshape(N, 1)
                qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
                qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

                x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
                xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
                num_times = math.ceil(self.t_total / dt)
                init_xs, init_us = gen_init_guess_from_q_traj(q_traj, N, num_times, x0, xf)

                scenario_name_dt_to_IT[scenario_name][dt] = (init_xs, init_us)
        return scenario_name_dt_to_IT

    def run_gs(self):
        """
        Runs the grid search and the forward simulation.
        Output:
        ------
        results: list[dict] : list of results
        """

        # cleanup the folder
        cleanup_folder(self.fp_folder_store)

        cases = list( product(self.weight_u_vec, self.weight_x_vec, self.weight_xf_vec, self.weight_obs_vec, 
                              self.alpha_log_vec, self.dt_vec, self.k_cont_vec, self.scenario_names) )

        print("Total number of cases: ", len(list(cases)) )
              
        file_names = []
        idx = 0
        for weight_u, weight_x, weight_xf, weight_obs, alpha_log, dt, k_controller, scenario_name in cases:
            # Create and store filenames in a txt so we can use it to resume later
            fn_base = get_fn_base(idx, scenario_name, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs, alpha_log, dt, self.robot_name)
            file_names.append(fn_base)
            idx += 1
            
        with open(self.fp_cases, 'w') as outfile:
            outfile.write('\n'.join(str(i) for i in file_names))

        results = []
        scenario_name_dt_to_IT = self.generate_scenario_name_dt_to_IT()

        print("Finished creation of initial guesses")

        with ProcessPool(max_workers=self.max_workers) as pool:
            idx = 0
            for weight_u, weight_x, weight_xf, weight_obs, alpha_log, dt, k_controller, scenario_name in cases:
            
                weight_obs_fin = weight_obs
                init_xs, init_us = scenario_name_dt_to_IT[scenario_name][dt]
                future = pool.schedule(
                    run_single,
                    args=(self.folder_scenarios, scenario_name, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin,
                            alpha_log, dt, self.robot_name, self.frame_names, self.t_total, init_xs, init_us),
                    timeout=self.timeout,
                )

                callback = create_callback_mp(self.fp_folder_store, idx, scenario_name, k_controller, weight_x, weight_u,
                                                weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, self.robot_name,
                                                results, self.fp_urdf, self.t_eval_fwd, self.t_total, self.folder_scenarios,
                                                self.ths)
                
                future.add_done_callback(callback)
            
                idx += 1
            
        pool.join()
        pool.close()

        return results
    
    def create_result_df(self, results):
        df = pd.DataFrame(results)
        fp_df = os.path.join(self.fp_folder_store, "data_table_croco_obs.csv")
        df.to_csv(fp_df)

    def start(self):
        results = self.run_gs()
        self.create_result_df(results)

    def resume(self):
        pass