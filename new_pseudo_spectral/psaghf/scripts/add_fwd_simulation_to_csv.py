"""
The goal of this script is to take as input a csv where each row corresponds to an AGHF
solution. THen to each row it will add the forward simulation results. The forward simulation
results consists of two things: u^2 after using the controller and the absolute difference
of the right BC (also called Xf).

The functions used here should be moved to PostProcessing soon.
"""

import os
import pandas as pd
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
import multiprocessing as mp
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
import numpy as np
from scipy.integrate import solve_ivp
import ipdb
from pebble import ProcessPool



def process_pickle_fwd_sim(fp, best_idx, dt):
    post_aghf = PostAghf(fp)
    result = load_from_pickle(fp)
    ps_values = result.sol[best_idx, :]
    t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )
    q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
    U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
    X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)

    lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                            X_aghf_t, t_interp, K_POS,
                                            K_VEL)
    x0 = post_aghf.X0
    t_simul = [ t_interp[0], t_interp[-1] ]
    solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t_interp)

    U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

    for ii in range(solution.y.shape[1]):
        # print(f"{ii} / {solution.y.shape[1]}")
        U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                    post_aghf.model, X_aghf_t, t_interp, K_POS, K_VEL)
    norm_u_real = np.sum(U_actual * U_actual, axis=1)
    u_sq_real = dt * np.sum(norm_u_real)

    dif_fin_state = np.abs(solution.y[:, -1] - post_aghf.Xf.squeeze())

    abs_diff_q_1, abs_diff_q_2, abs_diff_q_3, abs_diff_q_4, abs_diff_q_5 = [np.nan] * 5
    abs_diff_qd_1, abs_diff_qd_2, abs_diff_qd_3, abs_diff_qd_4, abs_diff_qd_5 = [np.nan] * 5
    N = post_aghf.N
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

    return {'u_sq_real': u_sq_real, 'abs_diff_q_1': abs_diff_q_1, 'abs_diff_q_2': abs_diff_q_2,
            'abs_diff_q_3': abs_diff_q_3, 'abs_diff_q_4': abs_diff_q_4, 'abs_diff_q_5': abs_diff_q_5,
            'abs_diff_qd_1': abs_diff_qd_1, 'abs_diff_qd_2': abs_diff_qd_2, 'abs_diff_qd_3': abs_diff_qd_3,
            'abs_diff_qd_4': abs_diff_qd_4, 'abs_diff_qd_5': abs_diff_qd_5, 'fp': fp}

K_POS = 10
K_VEL = 10
# FP_DF_ALL = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_1_5_multiple_scenarios_csv/result_1_5_multiple_scenarios_all.pkl"
FP_CSV = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_1_LINK_multiple_scenarios_csv/result_1_LINK_multiple_scenarios_corrected.csv"
MAX_WORKERS = 24
DT = 1e-2
TIMEOUT = 60 * 30 # NOTE CHANGE THIS FOR A REAL RUN

df_csv = pd.read_csv(FP_CSV)
# df_all = load_from_pickle(FP_DF_ALL)
fps = df_csv['fp'].values
best_idx_list = df_csv['best_idx'].values

fp_list = []
u_sq_real_list = []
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

timeouts = 0
unhandled_errors = 0
print("about to start the process pool")

with ProcessPool(max_workers=MAX_WORKERS) as pool:
    future_tasks = []
    for ii in range(len(fps)):
        if np.isnan(best_idx_list[ii]):
            continue
        else:
            future_tasks.append(pool.schedule(process_pickle_fwd_sim, (fps[ii], int(best_idx_list[ii]), DT), timeout=TIMEOUT))
    print("Total number of future tasks: ", len(future_tasks))

    for ii, future in enumerate(future_tasks):
        try:
            print(f"Processing {ii} / {len(future_tasks)}")
            result = future.result()
            fp_list.append(result['fp'])
            u_sq_real_list.append(result['u_sq_real'])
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
        except TimeoutError as error:
            print(f"Processing file {ii+1}/{len(future_tasks)}: {fps[ii]} timed out")
            timeouts += 1
        except Exception :
            print(f"Processing file {ii+1}/{len(future_tasks)}: {fps[ii]} unhandled exception.")
            unhandled_errors += 1
        
print("Number of unhandled errors: ", unhandled_errors)
print("Number of timeouts: ", timeouts)

# create a dataframe with the extra data
df_extra = pd.DataFrame({'fp': fp_list, 'u_sq_real': u_sq_real_list, 'abs_diff_q_1': abs_diff_q_1_list,
                        'abs_diff_q_2': abs_diff_q_2_list, 'abs_diff_q_3': abs_diff_q_3_list,
                        'abs_diff_q_4': abs_diff_q_4_list, 'abs_diff_q_5': abs_diff_q_5_list,
                        'abs_diff_qd_1': abs_diff_qd_1_list, 'abs_diff_qd_2': abs_diff_qd_2_list,
                        'abs_diff_qd_3': abs_diff_qd_3_list, 'abs_diff_qd_4': abs_diff_qd_4_list,
                        'abs_diff_qd_5': abs_diff_qd_5_list})

# merge df_csv and df_extra by column fp
df = pd.merge(df_csv, df_extra, on='fp')

# save dataframe to csv
fp_csv_out = os.path.join(os.path.dirname(FP_CSV), "result_1_LINK_corrected_with_fwd_sim.csv")
df.to_csv(fp_csv_out, index=False)



# fp_pickle = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_1_5_multiple_scenarios/name=pendulum-5-LINK-ic-low_acc-trial-9-p=15-s_max=10.0-k=50000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=24.90364384651184-fn_urdf=pen-5.urdf.pkl"
# best_s = 10
# dt = 1e-2
# data = process_pickle_fwd_sim(fp_pickle, best_s, df_all, dt)

ipdb.set_trace()
