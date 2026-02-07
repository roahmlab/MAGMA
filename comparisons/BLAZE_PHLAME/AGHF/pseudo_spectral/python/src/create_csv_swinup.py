# Load results after running grid search for the kinova arm.
# For the last set of coefficients compute the action function and the norm of cout.
# Create a table with time_solve, norm_cout, k, s_max, abs_tol, rel_tol
import swifter
import os
import pickle
import concurrent.futures
import pandas as pd
import ipdb
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
import aghf.aghf_pybind as aghf_pybind
from utils.cheb import get_q_func_q_mat
import pinocchio as pin
from utils.cheb import get_chebnodes_Ds
import numpy as np
import scipy.integrate as integrate
from aghf.pde import integrand_act_pino
from concurrent.futures import ProcessPoolExecutor
from tqdm import tqdm
from concurrent.futures import ProcessPoolExecutor, as_completed
import multiprocessing as mp

FOLDER_URDFS = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/pendulums/"

def load_pickle(file_path):
    with open(file_path, 'rb') as f:
        data = pickle.load(f)
    return data

def list_files(folder_path):
    files = [f for f in os.listdir(folder_path) if os.path.isfile(os.path.join(folder_path, f))]
    return files

def process_folder(folder_path):
    files = list_files(folder_path)

    ## FOR DEBUGGING
    # files = files[-10: ]
    ##
    # ipdb.set_trace()

    results = []
    with concurrent.futures.ThreadPoolExecutor() as executor:
        futures = {executor.submit(load_pickle, os.path.join(folder_path, file)): file for file in files}
        for future in concurrent.futures.as_completed(futures):
            file = futures[future]
            try:
                result = future.result()
                if isinstance(result, list):
                    # print("here")
                    if len(result) == 1:
                        result = result[0]
                        
                result["file_name"] = file  # Add file name to the result dictionary

                if 'scenario_name' in result:
                    result['scenario_name'] = result['scenario_name']
                
                results.append(result)
            except Exception as e:
                print(f"Error loading pickle from {file}: {e}")

    return results

def compute_cout(fp_urdf, row):
    # print(row.index)
    if isinstance(row['sol'], np.ndarray):
        if fp_urdf is None:
            n_links = int(row['n_links'])
            fp_urdf = FOLDER_URDFS + 'pen-' + str(n_links) + '.urdf'

        sol_coeff = row['sol'][-1, :].squeeze().astype(dtype=np.double, order='F')
        x0 = row['x0'].astype(dtype=np.double, order='F')
        xf = row['xf'].astype(dtype=np.double, order='F')
        N = row['N']
        s_value = 0.0
        NB = row['NB']
        k = row['k']
        j_type = row['j_type'].astype(dtype=np.double, order='F')
        result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F')
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)
        extra_args = {'print_debug': False}
        D = row['D'].astype(dtype=np.double, order='F')
        D2 = row['D2'].astype(dtype=np.double, order='F')
        cout = rhs_pde_pino_cpp(s_value, sol_coeff, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    else:
        cout = -np.inf
        
    return cout

def compute_ini_cout(fp_urdf, row):
    if isinstance(row['sol'], np.ndarray):
        if fp_urdf is None:
            n_links = int(row['n_links'])
            fp_urdf = FOLDER_URDFS + 'pen-' + str(n_links) + '.urdf'

        sol_coeff = row['sol'][0, :].squeeze().astype(dtype=np.double, order='F')
        x0 = row['x0'].astype(dtype=np.double, order='F')
        xf = row['xf'].astype(dtype=np.double, order='F')
        N = row['N']
        s_value = 0.0
        NB = row['NB']
        k = row['k']
        j_type = row['j_type'].astype(dtype=np.double, order='F')
        result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F')
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)
        extra_args = {'print_debug': False}
        D = row['D'].astype(dtype=np.double, order='F')
        D2 = row['D2'].astype(dtype=np.double, order='F')
        cout = rhs_pde_pino_cpp(s_value, sol_coeff, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    else:
        cout = -np.inf

    return cout


def compute_action_function(fp_urdf, row, dt):
    if isinstance(row['sol'], np.ndarray):
        if fp_urdf is None:
            n_links = int(row['n_links'])
            fp_urdf = FOLDER_URDFS + 'pen-' + str(n_links) + '.urdf'

        t = np.arange(-1, 1 + dt, dt)
        N = row['N']
        q_func, q_mat = get_q_func_q_mat(t, N)
        model = pin.buildModelFromUrdf(fp_urdf)
        NB = row['NB']
        k = row['k']
        aps = row['sol'][-1, :].squeeze().astype(dtype=np.double, order='F')
        x0 = row['x0'].astype(dtype=np.double, order='F')
        xf = row['xf'].astype(dtype=np.double, order='F')
        aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')
        chebnodes, D, D2 = get_chebnodes_Ds(N)
        x = np.vstack([xf.T, aps_helper, x0.T])
        dx = np.dot(D, x)
        integrand_lambda = lambda t: integrand_act_pino(t, q_func, x, dx, k, NB, model)
        actional = integrate.quad(integrand_lambda, chebnodes[-1], chebnodes[0], epsabs=1e-10, epsrel=1e-10,)[0]
    else:
        actional = -np.inf

    return actional

def compute_xp2_dxp1_dif(fp_urdf, row, dt):
    if isinstance(row['sol'], np.ndarray):
        if fp_urdf is None:
            n_links = int(row['n_links'])
            fp_urdf = FOLDER_URDFS + 'pen-' + str(n_links) + '.urdf'        
        t = np.arange(-1, 1 + dt, dt)
        N = row['N']
        q_func, q_mat = get_q_func_q_mat(t, N)
        model = pin.buildModelFromUrdf(fp_urdf)
        NB = row['NB']
        k = row['k']
        aps = row['sol'][-1, :].squeeze().astype(dtype=np.double, order='F')
        x0 = row['x0'].astype(dtype=np.double, order='F')
        xf = row['xf'].astype(dtype=np.double, order='F')
        aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')
        chebnodes, D, D2 = get_chebnodes_Ds(N)
        x = np.vstack([xf.T, aps_helper, x0.T])
        dx = np.dot(D, x)
        
        n_elem = x.shape[1] // 2
        # print("x shape: ", x.shape)
        # print("dx shape", dx.shape)
        xp2 = x[:, n_elem : ]
        dx_p1 = dx[:, :n_elem]
        # print(xp2)
        # print(dx_p1)
        # print(np.linalg.norm(xp2 - dx_p1))
        # ipdb.set_trace()
        return np.linalg.norm(xp2 - dx_p1) * k
    else:
        return -np.inf

def parallelize_row(row_dict, fp_urdf, dt):
    row = pd.Series(row_dict)
    cout = np.linalg.norm(compute_cout(fp_urdf, row))
    action_function = compute_action_function(fp_urdf, row, dt)
    dif_xp2_dxp1 = compute_xp2_dxp1_dif(fp_urdf, row, dt)

    cout_ini = np.linalg.norm(compute_ini_cout(fp_urdf, row))

    return {'cout': cout, 'action_function': action_function, 'k_times_dif_xp2_dxp1': dif_xp2_dxp1, 'cout_ini': cout_ini}

# Define a separate function to avoid lambda expression
def process_row(row_dict, fp_urdf, dt):
    return parallelize_row(row_dict, fp_urdf, dt)

def parallelize_dataframe(df, fp_urdf, dt):
    # Convert each row to a dictionary
    rows_as_dicts = df.to_dict(orient='records')

    # with concurrent.futures.ProcessPoolExecutor(max_workers=1) as executor:
    with concurrent.futures.ProcessPoolExecutor() as executor:
        results = list(tqdm(executor.map(process_row, rows_as_dicts, [fp_urdf]*len(df), [dt]*len(df)), total=len(df)))

    # Convert the list of results back to DataFrame
    df_results = pd.DataFrame(results)

    # Add the new columns to the original DataFrame
    df[['cout', 'action_function', 'k_times_dif_xp2_dxp1', 'cout_ini']] = df_results[['cout', 'action_function', 'k_times_dif_xp2_dxp1', 'cout_ini']]

    return df


if __name__ == "__main__":
    # folder_path = "/home/cesarch/repos/AGHF/pseudo_spectral/python/gs_v2"
    # folder_path = "/home/cesarch/repos/AGHF/pseudo_spectral/python/gs_kinova_NMT_no_barr"
    # folder_path = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kinova_no_obs_grid_search_selected_set_all_worlds"
    # folder_path = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_coarse_gs_obstacles"
    folder_path = "/home/cesarch/repos/AGHF/pseudo_spectral/python/pendulum_swingup_mini_batch"

    processed_data = process_folder(folder_path) # loads everything in parallel

    fp_urdf = None

    
    extra_args = { 'print_debug': False }
    dt = 1e-2

    # some of this columns might only work with obstacles
    cols_interest = ['N', 's_max', 't_solve', 'abs_tol', 'rel_tol', 'cout', 'action_function', 'k', 
                     'file_name', 'k_times_dif_xp2_dxp1', 'cout_ini', 'n_links', 'trail_idx']
    

    # Create a DataFrame
    df = pd.DataFrame(processed_data)

    # Commenting the next line might break old code
    # df = df.dropna(subset=['sol']).reset_index()

    # df = df.head(1)

    df = parallelize_dataframe(df, fp_urdf, dt)

    # df[['cout', 'action_function']] = df.apply(
    #     lambda row: pd.Series({
    #         'cout': np.linalg.norm(compute_cout(fp_urdf, row)),
    #         'action_function': compute_action_function(fp_urdf, row, dt)
    #     }), axis=1)


    df = df[cols_interest]

    # hard - coded this line because did not store the world
    # if 'world_name' not in df.columns:
    #     N_OBS_TO_WORLD = {
    #         8: 'world_15.mat',
    #         9: 'world_18.mat',
    #         6: 'world_11.mat',
    #         7: 'world_22.mat',
    #         10: 'world_84.mat',
    #         11: 'world_48.mat',
    #         12: 'world_65.mat',
    #         14: 'world_80.mat',
    #         13: 'world_90.mat',
    #         5: 'world_8.mat'}
        
    #     df['world_name'] = df['n_obstacles'].map(N_OBS_TO_WORLD)

    df.to_csv('pendulum_swingup_mini_batch.csv')