"""
In this script we run the experiment for the conde, lower half plane and swingup tasks for the n-link pendulum.
Where n goes from 1 to 5.
"""

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")

import ipdb
from ps_aghf.cheb import Cheb
from ps_aghf.utils import load_from_pickle
from ps_aghf.utils import cleanup_folder
import numpy as np
from scipy.io import loadmat
from scipy.io import savemat
import time
import os
from run_urdf import run_croco
import math
import inspect
from run_urdf import make_dict_storage
from run_urdf import save_to_pickle
from run_urdf import gen_init_guess
import ipdb
from datetime import datetime
from multiprocessing import Pool
from functools import partial
from multiprocessing.pool import AsyncResult
import time
from multiprocessing import TimeoutError
import os
import math
import multiprocessing
import inspect
from functools import partial
from pebble import ProcessPool, ProcessExpired
from concurrent.futures import TimeoutError


FP_DATA_ICS = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_all_pendulum_easy_hard/pendulum_ic_easy_hard.pkl"
# Load the test cases
data = load_from_pickle(FP_DATA_ICS)
N_links_vec = [1, 2, 3, 4, 5]
NUM_TRIALS = 1
t_final = 2.0 # total time, even though we start in -1
dt_vec = [1e-2, 1e-3, 1e-4]
# weight_x = 1e-2
# weight_u = 1e-3
# weight_xf = 1e3
weight_x = 0
weight_u = 1
weight_xf_vec = [1000, 1000000, 100]
MAX_WORKERS = 10
n_link_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}
TIMEOUT = 60
IC_types = ["line", "low_acc"]
P_VEC = [5, 10, 15, 16, 17, 18, 19, 20, 25, 30, 35, 40]  # Obtained this from the GS I did in python
FOLDER_STORE = "1_5_cone_hlp_swing"
cleanup_folder(FOLDER_STORE)
# ipdb.set_trace()

def process_task(dt, N, robot_name, X0_mat, Xf_mat, ic_type, p, ii, weight_x, weight_u, weight_xf):
    num_times = math.ceil(t_final / dt)
    X0 = X0_mat[:, ii].reshape(-1, 1)
    Xf = Xf_mat[:, ii].reshape(-1, 1)
    init_xs, init_us = gen_init_guess(X0, Xf, ic_type, num_times + 1, N, p)
    X, U, t_solve = run_croco(X0, Xf, weight_x=weight_x, weight_u=weight_u,
                              weight_xf=weight_xf, robot_name=robot_name, dt=dt, N=num_times,
                              init_xs=init_xs, init_us=init_us)
    cost_helper = inspect.getsource(run_croco)
    res = make_dict_storage(X0, Xf, weight_x, weight_u, weight_xf, robot_name, dt,
                            N, X, U, t_solve, cost_helper, init_xs, init_us)
    res['n_links'] = N
    res['X0_str'] = str(X0)
    res['Xf_str'] = str(Xf)
    res['ic_type'] = ic_type
    res['p'] = p
    res['idx'] = ii
    res['weight_x'] = weight_x
    res['weight_u'] = weight_u
    res['weight_xf'] = weight_xf
    fn_store = f"ps-aghf_n-links={N}-ic_type={ic_type}-dt={dt}-idx={ii}-p={p}-weight_xf={weight_xf}.pkl"
    fp_store = os.path.join(FOLDER_STORE, fn_store)
    save_to_pickle(res, fp_store)

# Create a process pool

n_cases = len(N_links_vec) * len(dt_vec) * len(weight_xf_vec) * len(IC_types) * len(P_VEC) * data[1][0].shape[1]
print("num cases: ", n_cases)

# pool = multiprocessing.Pool(processes=MAX_WORKERS)
# for dt in dt_vec:
#     for N in N_links_vec:
#         robot_name = n_link_to_robot_name[N]
#         X0_mat = data[N][0]
#         Xf_mat = data[N][1]
#         n_runs = X0_mat.shape[1]
#         for ii in range(n_runs):
#             for ic_type in IC_types:
#                 for p in P_VEC:
#                     for weight_xf in weight_xf_vec:
#                         partial_func = partial(process_task, dt, N, robot_name, X0_mat, 
#                                             Xf_mat, ic_type, p, ii, weight_x, weight_u, weight_xf)
#                         pool.apply_async(partial_func)
                        # pool.apply_async(apply_async_with_timeout, (pool, partial_func, TIMEOUT))
with ProcessPool(max_workers=MAX_WORKERS) as pool:
    future_tasks = []
    
    for dt in dt_vec:
        for N in N_links_vec:
            robot_name = n_link_to_robot_name[N]
            X0_mat = data[N][0]
            Xf_mat = data[N][1]
            n_runs = X0_mat.shape[1]
            for ii in range(n_runs):
                for ic_type in IC_types:
                    for p in P_VEC:
                        for weight_xf in weight_xf_vec:
                            partial_func = partial(process_task, dt, N, robot_name, X0_mat,
                                                   Xf_mat, ic_type, p, ii, weight_x, weight_u, weight_xf)
                            future = pool.schedule(partial_func, timeout=TIMEOUT)
                            future_tasks.append(future)
    
    # Collect results, handle timeouts and other exceptions
    for future in future_tasks:
        try:
            result = future.result()  # This will block until the individual task is completed or timeout
            # Here you could also check for result and do something with it
        except TimeoutError as e:
            print(f"A task ran into a timeout: {e}")
        except ProcessExpired as e:
            print(f"A process expired unexpectedly: {e}")
        except Exception as e:
            print(f"A task raised an exception: {e}")



# Close the pool and wait for all processes to finish
# pool.close()
# pool.join()

# ipdb.set_trace()
