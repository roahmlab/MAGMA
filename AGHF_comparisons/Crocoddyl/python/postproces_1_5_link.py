import os
import math
import multiprocessing
import inspect
from functools import partial
from pebble import ProcessPool
import pandas as pd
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
import os
import math
import multiprocessing
import inspect
from functools import partial
import pandas as pd
from fwd_sim import ode_fwd_integrate
from fwd_sim import get_u_curr
import pandas as pd
from itertools import product
import pinocchio as pin
from scipy.integrate import solve_ivp

from fwd_sim import ode_fwd_integrate
from fwd_sim import get_u_curr
# Define your functions and constants here

def compute_u_sq(U, dt):
    """
    Compute the square of the control effort.

    Args:
        U (np.ndarray): The control input.
        dt (float): The time step.

    Returns:
        float: The square of the control effort.
    """
    return np.sum(U**2) * dt

MAX_WORKERS = multiprocessing.cpu_count() - 2
TIMEOUT = None

FOLDER_PICKLES = "1_5_cone_hlp_swing"
# Define the folder to store the resulting dataframe
output_folder = "data_1_5_csv"
# Create the output folder if it doesn't exist
if not os.path.exists(output_folder):
    os.makedirs(output_folder)

# parameters for the forward simulation
k_pos = 10
k_vel = 10
t_final = 2.0

# Define a function to process each file
def process_file(file_name):
    file_path = os.path.join(FOLDER_PICKLES, file_name)
    # Load pickle
    res = load_from_pickle(file_path)
    # Extract data
    N = res['N']
    p = res['p']
    X0_str = res['X0_str']
    Xf_str = res['Xf_str']
    ic_type = res['ic_type']
    dt = res['dt']
    t_solve = res['t_solve']
    # Compute u_sq
    U = res['U']
    dt = res['dt']
    X = res['X']
    N = res['N']
    u_sq = compute_u_sq(U, dt)
    idx = res['idx']
    weight_xf = res['weight_xf']

    # Forward simulation
    num_times = math.ceil(t_final / dt)
    t_u = np.linspace(0, t_final - dt, num_times)
    t_x = np.linspace(0, t_final, num_times + 1)
    fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
    model = pin.buildModelFromUrdf(fp_urdf)
    lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U, t_u, model, X, t_x, k_pos, k_vel)
    X0 = res['x0']
    Xf = res['xf']
    t_simul = [t_x[0], t_x[-1]]
    solution = solve_ivp(lam_ode, t_simul, X0.squeeze(), method='RK45', t_eval=t_x)
    dif_fin_state = np.abs(solution.y[:, -1] - Xf.squeeze())
    U_actual = np.zeros(shape=(t_u.shape[0], N))
    for ii in range(solution.y.shape[1]-1):
        U_actual[ii, :] = get_u_curr(t_u[ii], solution.y[:, ii], U, t_u, model, X, t_x, k_pos, k_vel)
    u_sq_real = np.sum(U_actual**2) * dt

    abs_diff_q_1, abs_diff_q_2, abs_diff_q_3, abs_diff_q_4, abs_diff_q_5 = [np.nan] * 5
    abs_diff_qd_1, abs_diff_qd_2, abs_diff_qd_3, abs_diff_qd_4, abs_diff_qd_5 = [np.nan] * 5

    if N >= 1:
        abs_diff_q_1 = dif_fin_state[0]
        abs_diff_qd_1 = dif_fin_state[1]
    if N >= 2:
        abs_diff_q_2 = dif_fin_state[2]
        abs_diff_qd_2 = dif_fin_state[3]
    if N >= 3:
        abs_diff_q_3 = dif_fin_state[4]
        abs_diff_qd_3 = dif_fin_state[5]
    if N >= 4:
        abs_diff_q_4 = dif_fin_state[6]
        abs_diff_qd_4 = dif_fin_state[7]
    if N >= 5:
        abs_diff_q_5 = dif_fin_state[8]
        abs_diff_qd_5 = dif_fin_state[9]

    return {
        'N': N, 'p': p, 'X0_str': X0_str, 'Xf_str': Xf_str, 'ic_type': ic_type,
        'dt': dt, 'u_sq': u_sq, 't_solve': t_solve, 'idx': idx, 'weight_xf': weight_xf,
        'abs_diff_q_1': abs_diff_q_1, 'abs_diff_q_2': abs_diff_q_2, 'abs_diff_q_3': abs_diff_q_3,
        'abs_diff_q_4': abs_diff_q_4, 'abs_diff_q_5': abs_diff_q_5,
        'abs_diff_qd_1': abs_diff_qd_1, 'abs_diff_qd_2': abs_diff_qd_2,
        'abs_diff_qd_3': abs_diff_qd_3, 'abs_diff_qd_4': abs_diff_qd_4,
        'abs_diff_qd_5': abs_diff_qd_5, 'u_sq_real': u_sq_real
    }

# Get list of files
files = [file_name for file_name in os.listdir(FOLDER_PICKLES) if file_name.endswith('.pkl')]

# # Initialize lists to store data
N_list = []
p_list = []
X0_str_list = []
Xf_str_list = []
ic_type_list = []
dt_list = []
u_sq_list = []
t_solve_list = []
idx_list = []
weight_xf_list = []
abs_diff_q_1_list = []
abs_diff_q_2_list = []
abs_diff_q_3_list = []
abs_diff_q_4_list = []
abs_diff_q_5_list = []
abs_diff_qd_1_list = []
abs_diff_qd_2_list = []
abs_diff_qd_3_list = []
abs_diff_qd_4_list = []
abs_diff_qd_5_list = []
u_sq_real_list = []

# Use ProcessPool to parallelize the loop
# with ProcessPool(max_workers=MAX_WORKERS) as pool:
#     future = pool.map(process_file, files)
#     for i, result in enumerate(future.result()):
#         print(f"Processing file {i+1}/{len(files)}: {files[i]}")
#         # Store the result in the corresponding lists
#         N_list.append(result['N'])
#         p_list.append(result['p'])
#         X0_str_list.append(result['X0_str'])
#         Xf_str_list.append(result['Xf_str'])
#         ic_type_list.append(result['ic_type'])
#         dt_list.append(result['dt'])
#         u_sq_list.append(result['u_sq'])
#         t_solve_list.append(result['t_solve'])
#         idx_list.append(result['idx'])
#         weight_xf_list.append(result['weight_xf'])
#         abs_diff_q_1_list.append(result['abs_diff_q_1'])
#         abs_diff_q_2_list.append(result['abs_diff_q_2'])
#         abs_diff_q_3_list.append(result['abs_diff_q_3'])
#         abs_diff_q_4_list.append(result['abs_diff_q_4'])
#         abs_diff_q_5_list.append(result['abs_diff_q_5'])
#         abs_diff_qd_1_list.append(result['abs_diff_qd_1'])
#         abs_diff_qd_2_list.append(result['abs_diff_qd_2'])
#         abs_diff_qd_3_list.append(result['abs_diff_qd_3'])
#         abs_diff_qd_4_list.append(result['abs_diff_qd_4'])
#         abs_diff_qd_5_list.append(result['abs_diff_qd_5'])
#         u_sq_real_list.append(result['u_sq_real'])

# modify to handle timeouts
with ProcessPool(max_workers=MAX_WORKERS) as pool:
    future_tasks = []
    for file_name in files:
        future_tasks.append(pool.schedule(process_file, args=[file_name], timeout=TIMEOUT))
    print("Total number of future_tasks: ", len(future_tasks))

    # now we obtain the results
    unhandled_errors = 0
    timeouts = 0
    
    for i, future in enumerate(future_tasks):
        # print(f"Processing file {i+1}/{len(files)}")
        try:
            print(f"Processing file {i+1}/{len(files)}: {files[i]}")
            result = future.result()
            # Store the result in the corresponding lists
            N_list.append(result['N'])
            p_list.append(result['p'])
            X0_str_list.append(result['X0_str'])
            Xf_str_list.append(result['Xf_str'])
            ic_type_list.append(result['ic_type'])
            dt_list.append(result['dt'])
            u_sq_list.append(result['u_sq'])
            t_solve_list.append(result['t_solve'])
            idx_list.append(result['idx'])
            weight_xf_list.append(result['weight_xf'])
            abs_diff_q_1_list.append(result['abs_diff_q_1'])
            abs_diff_q_2_list.append(result['abs_diff_q_2'])
            abs_diff_q_3_list.append(result['abs_diff_q_3'])
            abs_diff_q_4_list.append(result['abs_diff_q_4'])
            abs_diff_q_5_list.append(result['abs_diff_q_5'])
            abs_diff_qd_1_list.append(result['abs_diff_qd_1'])
            abs_diff_qd_2_list.append(result['abs_diff_qd_2'])
            abs_diff_qd_3_list.append(result['abs_diff_qd_3'])
            abs_diff_qd_4_list.append(result['abs_diff_qd_4'])
            abs_diff_qd_5_list.append(result['abs_diff_qd_5'])
            u_sq_real_list.append(result['u_sq_real'])
        except TimeoutError as error:
            print(f"Processing file {i+1}/{len(files)}: {files[i]} timed out")
            timeouts += 1
        except Exception:
            print(f"Processing file {i+1}/{len(files)}: {files[i]} unhandled error")
            unhandled_errors += 1

print("Number of unhandled errors: ", unhandled_errors)
print("Number of timeouts: ", timeouts)
# Create DataFrame
data = {
    'N': N_list,
    'p': p_list,
    'X0_str': X0_str_list,
    'Xf_str': Xf_str_list,
    'ic_type': ic_type_list,
    'dt': dt_list,
    'u_sq': u_sq_list,
    't_solve': t_solve_list,
    'idx': idx_list,
    'weight_xf': weight_xf_list,
    'abs_diff_q_1': abs_diff_q_1_list,
    'abs_diff_q_2': abs_diff_q_2_list,
    'abs_diff_q_3': abs_diff_q_3_list,
    'abs_diff_q_4': abs_diff_q_4_list,
    'abs_diff_q_5': abs_diff_q_5_list,
    'abs_diff_qd_1': abs_diff_qd_1_list,
    'abs_diff_qd_2': abs_diff_qd_2_list,
    'abs_diff_qd_3': abs_diff_qd_3_list,
    'abs_diff_qd_4': abs_diff_qd_4_list,
    'abs_diff_qd_5': abs_diff_qd_5_list,
    'u_sq_real': u_sq_real_list
}

df = pd.DataFrame(data)

# Save DataFrame to CSV
output_file = os.path.join(output_folder, "data_1_5_no_timeout.csv")
df.to_csv(output_file, index=False)


# import sys
# sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")

# import ipdb
# from ps_aghf.cheb import Cheb
# from ps_aghf.utils import load_from_pickle
# from ps_aghf.utils import cleanup_folder
# import numpy as np
# from scipy.io import loadmat
# from scipy.io import savemat
# import time
# import os
# from run_urdf import run_croco
# import math
# import inspect
# from run_urdf import make_dict_storage
# from run_urdf import save_to_pickle
# from run_urdf import gen_init_guess
# import ipdb
# from datetime import datetime
# import os
# import math
# import multiprocessing
# import inspect
# from functools import partial
# import pandas as pd
# from fwd_sim import ode_fwd_integrate
# from fwd_sim import get_u_curr
# import pandas as pd
# from itertools import product
# import pinocchio as pin
# from scipy.integrate import solve_ivp

# from fwd_sim import ode_fwd_integrate
# from fwd_sim import get_u_curr


# """
# FOLDER_PICKLES is a folder that contains a bunch of pickles.
# Now create a dataframe, where each row will coreespond to a pickle.
# The columns will be N, p, X0_str, Xf_str, ic_type, dt, u_sq, t_solve
# For each pickle
#     Load the pickle using load_from_pickle(file_path)
#     From res extract res['dt'], and the values associated with the keys  'N', 'X0_str', 'Xf_str', 'ic_type', 
#         'p', 't_solve' for each. Use these to fill the corresponding columns
#     To compute the value corresponding to column 'u_sq', use the function compute_u_sq(U, dt) where U was obtained 
#         from the pickle as res['U'] and dt from res['dt']. Note, I will provide the function compute_u_sq
#     Store the resulting dataframe in folder "data_1_5_csv"    
# """

# def compute_u_sq(U, dt):
#     """
#     Compute the square of the control effort.

#     Args:
#         U (np.ndarray): The control input.
#         dt (float): The time step.

#     Returns:
#         float: The square of the control effort.
#     """
#     return np.sum(U**2) * dt

# FOLDER_PICKLES = "1_5_cone_hlp_swing"
# # Define the folder to store the resulting dataframe
# output_folder = "data_1_5_csv"
# # Create the output folder if it doesn't exist
# if not os.path.exists(output_folder):
#     os.makedirs(output_folder)

# # parameters for the forward simulation
# k_pos = 10
# k_vel = 10
# t_final = 2.0


# # Initialize lists to store data
# N_list = []
# p_list = []
# X0_str_list = []
# Xf_str_list = []
# ic_type_list = []
# dt_list = []
# u_sq_list = []
# t_solve_list = []
# idx_list = []
# weight_xf_list = []
# abs_diff_q_1_list = []
# abs_diff_q_2_list = []
# abs_diff_q_3_list = []
# abs_diff_q_4_list = []
# abs_diff_q_5_list = []
# abs_diff_qd_1_list = []
# abs_diff_qd_2_list = []
# abs_diff_qd_3_list = []
# abs_diff_qd_4_list = []
# abs_diff_qd_5_list = []
# u_sq_real_list = []
# """
# Add code to forward simulate and compare
#     final state with forward simulation vs final state Xf(the BC)
# """

# # Iterate through each pickle file
# for ii, file_name in enumerate(os.listdir(FOLDER_PICKLES)):
#     print(f"Processing file {ii+1}/{len(os.listdir(FOLDER_PICKLES))}")
#     if file_name.endswith('.pkl'):
#         file_path = os.path.join(FOLDER_PICKLES, file_name)
#         # Load pickle
#         res = load_from_pickle(file_path)
#         # Extract data
#         N_list.append(res['N'])
#         p_list.append(res['p'])
#         X0_str_list.append(res['X0_str'])
#         Xf_str_list.append(res['Xf_str'])
#         ic_type_list.append(res['ic_type'])
#         dt_list.append(res['dt'])
#         t_solve_list.append(res['t_solve'])
#         # Compute u_sq
#         U = res['U']
#         dt = res['dt']
#         X = res['X']
#         N = res['N']
#         u_sq_list.append(compute_u_sq(U, dt))
#         idx_list.append(res['idx'])
#         weight_xf_list.append(res['weight_xf'])

#         # Forward simulation
#         num_times = math.ceil(t_final / dt)
#         t_u = np.linspace(0, t_final - dt, num_times)
#         t_x = np.linspace(0, t_final, num_times + 1)
#         fp_urdf = os.path.join(os.getcwd(), 
#                                f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
#         model = pin.buildModelFromUrdf(fp_urdf)
#         lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U, t_u, model, 
#                                                    X, t_x, k_pos,
#                                                    k_vel)
#         X0 = res['x0']
#         Xf = res['xf']
#         t_simul = [ t_x[0], t_x[-1] ]
#         solution = solve_ivp(lam_ode, t_simul, X0.squeeze(), method='RK45', t_eval=t_x)
#         dif_fin_state = np.abs(solution.y[:, -1] - Xf.squeeze())
#         U_actual = np.zeros(shape=(t_u.shape[0], N))
#         for ii in range(solution.y.shape[1]-1):
#             # print(f"{ii} / {solution.y.shape[1]}")
#             U_actual[ii, :] = get_u_curr(t_u[ii], solution.y[:, ii], U, t_u, 
#                                         model, X, t_x, k_pos, k_vel)
#         u_sq_real = np.sum(U_actual**2) * dt

#         if N >= 1:
#             abs_diff_q_1_list.append(dif_fin_state[0])
#             abs_diff_qd_1_list.append(dif_fin_state[1])
#         else:
#             abs_diff_q_1_list.append(np.nan)
#             abs_diff_qd_1_list.append(np.nan)
#         if N >= 2:
#             abs_diff_q_2_list.append(dif_fin_state[2])
#             abs_diff_qd_2_list.append(dif_fin_state[3])
#         else:
#             abs_diff_q_2_list.append(np.nan)
#             abs_diff_qd_2_list.append(np.nan)
#         if N >= 3:
#             abs_diff_q_3_list.append(dif_fin_state[4])
#             abs_diff_qd_3_list.append(dif_fin_state[5])
#         else:
#             abs_diff_q_3_list.append(np.nan)
#             abs_diff_qd_3_list.append(np.nan)
#         if N >= 4:
#             abs_diff_q_4_list.append(dif_fin_state[6])
#             abs_diff_qd_4_list.append(dif_fin_state[7])
#         else:
#             abs_diff_q_4_list.append(np.nan)
#             abs_diff_qd_4_list.append(np.nan)
#         if N >= 5:
#             abs_diff_q_5_list.append(dif_fin_state[8])
#             abs_diff_qd_5_list.append(dif_fin_state[9])
#         else:
#             abs_diff_q_5_list.append(np.nan)
#             abs_diff_qd_5_list.append(np.nan)

# # Create DataFrame
# data = {
#     'N': N_list,
#     'p': p_list,
#     'X0_str': X0_str_list,
#     'Xf_str': Xf_str_list,
#     'ic_type': ic_type_list,
#     'dt': dt_list,
#     'u_sq': u_sq_list,
#     't_solve': t_solve_list,
#     'idx': idx_list,
#     'weight_xf': weight_xf_list
# }

# df = pd.DataFrame(data)

# # Save DataFrame to CSV
# output_file = os.path.join(output_folder, "data_1_5.csv")
# df.to_csv(output_file, index=False)