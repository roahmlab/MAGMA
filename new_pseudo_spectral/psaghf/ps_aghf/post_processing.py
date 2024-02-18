"""
    The main goal of this class/functions/code is to generate a csv that summarizes the result
    of a set of experiments.
    It will have a secondary functionality of generating the tables that will be used in the paper.
"""

from concurrent.futures import ProcessPoolExecutor
from .utils import load_from_pickle
from tqdm import tqdm
import os
import pandas as pd
from .aghf import PostAghf


class PostProcessing:
    def __init__(self, fp_folder_input, fp_folder_output, dt):
        """
        Args:
            dt: float: time step used in the integration to obtain u squared
        """
        self.fp_folder_input = fp_folder_input
        self.fp_folder_output = fp_folder_output
        self.dt = dt
    
    """
    Get list of all files in folder. (they should be pickles)
    In parallel, for each file:
        Load pickle
        Create dictionary with the row data
        Return dictionary
    Create dataframe from list of dictionaries
    Store dataframe as csv in `fp_folder_output`
    """
    def process_pickle(self, fp):
        post_aghf = PostAghf(fp)
        # p, s_max, k, abs_tol, rel_tol, N
        p = post_aghf.pset.p
        s_max = post_aghf.pset.s_max
        k = post_aghf.pset.k
        abs_tol = post_aghf.pset.abs_tol
        rel_tol = post_aghf.pset.rel_tol
        N = post_aghf.N
        # t_solve
        t_solve = post_aghf.first_result.t_solve
        
        # cout_ini, cout_fin, action_function_ini, action_function_fin
        # dif_velocities_ini, dif_velocities_end
        # dif_accelerations_ini, dif_accelerations_end
        # norm_u2_ini, norm_u2_end
        sol = post_aghf.first_result.sol
        action_functional_vec, vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec =\
            post_aghf.compute_ini_fin_quantities(self.dt, sol)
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
            'norm_ps_values_ds_ini': norm_ps_values_ds_vec[0],
            'norm_ps_values_ds_fin': norm_ps_values_ds_vec[-1],
            'norm_u2_ini': u_sq_vec[0],
            'norm_u2_fin': u_sq_vec[-1]
        }
        return data_dict


    def main(self):
        files = os.listdir(self.fp_folder_input)
        fps = [os.path.join(self.fp_folder_input, f) for f in files]
        with ProcessPoolExecutor() as executor:
            results = list(tqdm(executor.map(self.process_pickle, fps), total=len(fps)))
            # results = list(tqdm(executor.map(self.load_pickle, fps), total=len(fps)))
        df = pd.DataFrame(results)
        return df
