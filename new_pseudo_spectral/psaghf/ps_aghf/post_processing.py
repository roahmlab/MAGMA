"""
    The main goal of this class/functions/code is to generate a csv that summarizes the result
    of a set of experiments.
    It will have a secondary functionality of generating the tables that will be used in the paper.
"""

from concurrent.futures import ProcessPoolExecutor
from .utils import load_from_pickle
from .utils import save_to_pickle
from tqdm import tqdm
import os
import pandas as pd
import numpy as np
from .aghf import PostAghf
import ipdb
from .utils import cleanup_folder

class PostProcessing:
    def __init__(self, fp_folder_input, fp_folder_output, dt):
        """
        Args:
            dt: float: time step used in the integration to obtain u squared
        """
        self.fp_folder_input = fp_folder_input
        self.fp_folder_output = fp_folder_output
        cleanup_folder(self.fp_folder_output)
        self.dt = dt
    
    def process_pickle(self, fp):
        """
        Get list of all files in folder. (they should be pickles)
        In parallel, for each file:
            Load pickle
            Create dictionary with the row data
            Return dictionary
        Create dataframe from list of dictionaries
        Store dataframe as csv in `fp_folder_output`
        """
        post_aghf = PostAghf(fp)
        
        # p, s_max, k, abs_tol, rel_tol, N
        p = post_aghf.pset.p
        s_max = post_aghf.pset.s_max
        k = post_aghf.pset.k
        abs_tol = post_aghf.pset.abs_tol
        rel_tol = post_aghf.pset.rel_tol
        N = post_aghf.N
        t_solve = post_aghf.first_result.t_solve
        run_name = post_aghf.pset.name
        ic_type = post_aghf.pset.IC_type
        scenario_idx = post_aghf.pset.scenario_idx
        
        # cout_ini, cout_fin, action_function_ini, action_function_fin
        # dif_velocities_ini, dif_velocities_end
        # dif_accelerations_ini, dif_accelerations_end
        # norm_u2_ini, norm_u2_end
        sol = post_aghf.first_result.sol
        
        if len(sol) == 0:
            data_dict = {
                'p': p,
                's_max': s_max,
                'k': k,
                'abs_tol': abs_tol,
                'rel_tol': rel_tol,
                'N': N,
                't_solve': 9999,
                'action_functional_ini': 0,
                'action_functional_fin': 0,
                'vel_dif_ini': 0,
                'vel_dif_fin': 0,
                'accel_dif_ini': 0,
                'accel_dif_fin': 0,
                'norm_ps_values_ds_ini': 0,
                'norm_ps_values_ds_fin': 0,
                'norm_u2_ini': 0,
                'norm_u2_fin': 0,
                'fp': fp,
                'name': run_name,
                'ic_type': ic_type,
                'x0': str(post_aghf.X0),
                'xf': str(post_aghf.Xf),
                'scenario_idx': scenario_idx,
            }
        else:
            action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec,\
                u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = \
                    post_aghf.compute_along_s(self.dt, sol)
            
            name_to_data = {'action_functional': action_functional_vec, 'vel_dif': vel_dif_vec,
                            'accel_dif': accel_dif_vec, 'norm_dps_values_ds': norm_dps_values_ds_vec,
                            'u_sq': u_sq_vec}
            data_dict = {
                'p': p,
                's_max': s_max,
                'k': k,
                'abs_tol': abs_tol,
                'rel_tol': rel_tol,
                'N': N,
                't_solve': t_solve,
                'action_functional_ini': action_functional_vec[0],
                'action_functional_fin': action_functional_vec[-1],
                'vel_dif_ini': vel_dif_vec[0],
                'vel_dif_fin': vel_dif_vec[-1],
                'accel_dif_ini': accel_dif_vec[0],
                'accel_dif_fin': accel_dif_vec[-1],
                'norm_ps_values_ds_ini': norm_dps_values_ds_vec[0],
                'norm_ps_values_ds_fin': norm_dps_values_ds_vec[-1],
                'norm_u2_ini': u_sq_vec[0],
                'norm_u2_fin': u_sq_vec[-1],
                'fp': fp,
                'real_s_span': real_s_span,
                'name': run_name,
                'ic_type': ic_type,
                'x0': str(post_aghf.X0),
                'xf': str(post_aghf.Xf),       
                'scenario_idx': scenario_idx,         
            }

            # add vectors of values along the way for plotting
            for name, vec in name_to_data.items():
                data_dict[name] = vec

            # adding best values and the s value corresponding to the index of the best
            # for name, vec in name_to_data.items():
            #     best_idx = np.argmin(vec)
            #     data_dict[f'best_{name}'] = vec[best_idx]
            #     data_dict[f'best_idx_{name}'] = best_idx
            #     data_dict[f'best_s_{name}'] = real_s_span[best_idx]

            # we obtain the best idx and s with respect to u_sq
            # then we report the corresponding values for vel_dif, accel_dif, norm_dps_values_ds,
            # action functional
            best_idx = np.argmin(u_sq_vec)
            data_dict['best_idx'] = best_idx
            data_dict['best_s'] = real_s_span[best_idx]
            data_dict['best_u_sq'] = u_sq_vec[best_idx]
            data_dict['best_vel_dif'] = vel_dif_vec[best_idx]
            data_dict['best_accel_dif'] = accel_dif_vec[best_idx]
            data_dict['best_norm_dps_values_ds'] = norm_dps_values_ds_vec[best_idx]

            # add trajectories
            data_dict['Q_mat'] = Q_mat
            data_dict['Qd_mat'] = Qd_mat
            data_dict['Qdd_mat'] = Qdd_mat
            data_dict['U_mat'] = U_mat

        return data_dict
    
    def process_pickle_simple(self, fp):
        post_aghf = PostAghf(fp)

    def run(self, fn_table, fn_all, max_workers=24, light=False):
        """
        fn_table: str: table that stores the results without data along the way
        fn_all: str: table that stores the results with data along the way
        """
        files = os.listdir(self.fp_folder_input)
        fps = [os.path.join(self.fp_folder_input, f) for f in files if f.endswith(".pkl")]


        with ProcessPoolExecutor(max_workers) as executor:
            # ipdb.set_trace()
            results = list(tqdm(executor.map(self.process_pickle, fps), total=len(fps)))
            # results = list(tqdm(executor.map(self.load_pickle, fps), total=len(fps)))

        rows_np_arrays = ['action_functional', 'vel_dif', 'accel_dif', 'norm_dps_values_ds', 'u_sq',
                          'real_s_span', 'Q_mat', 'Qd_mat', 'Qdd_mat', 'U_mat']
        results_csv = []
        for r in results:
            # create dictionary with the keys that are in r but not in rows_np_arrays
            r_csv = {k: r[k] for k in r if k not in rows_np_arrays}
            results_csv.append(r_csv)

        # create a dataframe that has no information along the way, this is easier to look at
        df = pd.DataFrame(results_csv)
        df.to_csv(os.path.join(self.fp_folder_output, fn_table) )

        # create a dataframe that has the information along the way, this is useful for plotting
        df_all = pd.DataFrame(results)
        save_to_pickle( df_all, os.path.join(self.fp_folder_output, fn_all) )
        return df, df_all

    def run_simple_csv(self, fn_table, max_workers=24):
        """
        Compute the values for the solution that depend only on the initial and final trajectory
        
        """
        files = os.listdir(self.fp_folder_input)
        fps = [os.path.join(self.fp_folder_input, f) for f in files]

        with ProcessPoolExecutor(max_workers) as executor:
            results = list(tqdm(executor.map(self.process_pickle_simple, fps), total=len(fps)))
