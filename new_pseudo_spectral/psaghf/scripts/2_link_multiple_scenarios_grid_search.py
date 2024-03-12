import multiprocessing as mp
import os
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.utils import load_from_pickle
from ps_aghf.post_processing import PostProcessing
from ps_aghf.parameter_set import generate_parameter_sets
import pandas as pd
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

def extract_values(row):
    parts = row['name'].split('-')
    ic_type = parts[parts.index('ic') + 1]
    trial_idx = parts[parts.index('trial') + 1]
    return pd.Series([ic_type, trial_idx])

def add_fwd_simulation(df_csv, max_workers, dt, timeout):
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
    print("about to start the process pool to add the fwd simulation")

    with ProcessPool(max_workers=max_workers) as pool:
        future_tasks = []
        for ii in range(len(fps)):
            if np.isnan(best_idx_list[ii]):
                continue
            else:
                future_tasks.append(pool.schedule(process_pickle_fwd_sim, (fps[ii], int(best_idx_list[ii]), dt), timeout=timeout))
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
            
    print("Number of unhandled errors while fwd simulating: ", unhandled_errors)
    print("Number of timeouts while fwd simulating: ", timeouts)

    # create a dataframe with the extra data
    df_extra = pd.DataFrame({'fp': fp_list, 'u_sq_real': u_sq_real_list, 'abs_diff_q_1': abs_diff_q_1_list,
                            'abs_diff_q_2': abs_diff_q_2_list, 'abs_diff_q_3': abs_diff_q_3_list,
                            'abs_diff_q_4': abs_diff_q_4_list, 'abs_diff_q_5': abs_diff_q_5_list,
                            'abs_diff_qd_1': abs_diff_qd_1_list, 'abs_diff_qd_2': abs_diff_qd_2_list,
                            'abs_diff_qd_3': abs_diff_qd_3_list, 'abs_diff_qd_4': abs_diff_qd_4_list,
                            'abs_diff_qd_5': abs_diff_qd_5_list})

    # merge df_csv and df_extra by column fp
    df = pd.merge(df_csv, df_extra, on='fp')
    return df


FP_DATA = os.path.join(os.getcwd(), "storage/", "data_all_pendulum_easy_hard", "pendulum_ic_easy_hard.pkl")
data = load_from_pickle(FP_DATA)

FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", "data_2_LINK_multiple_scenarios")
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", "data_2_LINK_multiple_scenarios_csv")
FN_TABLE = "result_2_LINK_multiple_scenarios.csv"
FN_TABLE_CORRECTED = "result_2_LINK_multiple_scenarios_corrected.csv"
FN_ALL = "result_2_LINK_multiple_scenarios_all.pkl"
FP_TABLE_CORRECTED = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE_CORRECTED)

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
NS_POINTS = int(50)


S_MAX_VEC = [100]
K_VEC = [1e2, 5e2, 1e3, 5e3, 1e4, 5e4, 1e5, 5e5, 1e6]
P_VEC = [5, 10, 15, 16, 17, 18, 19, 20, 25,  30, 35, 40, 50, 60, 70, 80, 90, 100, 110, 120]

# S_MAX_VEC = [1] # NOTE: for a test run
# K_VEC = [1e2, 1] # NOTE: for a test run
# P_VEC = [5, 6] # NOTE: for a test run

IC_TYPE_VEC = ["low_acc"]
N_LINKS_VEC = [2]
MAX_WORKERS = mp.cpu_count()
TIMEOUT = 60 * 50 # seconds
SET_OBSTACLES = False
PRINT_DEBUG = False

# main
all_psets = []
for N in N_LINKS_VEC:
    X0_mat = data[N][0]
    Xf_mat = data[N][1]
    for ii in range(X0_mat.shape[1]):
        for ic_type in IC_TYPE_VEC:
            X0 = X0_mat[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')
            Xf = Xf_mat[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')
            run_name = f"pendulum-{N}-LINK-ic-{ic_type}-trial-{ii}"
            j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
            fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
            curr_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, run_name,
                                             METHOD_NAME, MAX_STEPS, NS_POINTS, N, j_type, fp_urdf,
                                             X0, Xf, IC_type=ic_type)
            all_psets = all_psets + curr_psets

print("number of cases: ", len(all_psets))
print("number of workers: ", MAX_WORKERS)
cleanup_folder(FP_FOLDER_STORE)
experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
print("starting experiments.")
experiment.run_parallel(max_workers=MAX_WORKERS)
print("finished experiments.")

print("Starting postprocessing")
pp = PostProcessing(FP_FOLDER_STORE, FP_FOLDER_OUTPUT, dt=1e-2)
df_csv_inc, _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)
# correct the csv
df_csv = df_csv_inc.copy()
df_csv[['ic_type', 'trial_idx']] = df_csv.apply(extract_values, axis=1)
df_csv.to_csv(FP_TABLE_CORRECTED, index=False)

print("Finished postprocessing.")

# Now we add the forward simulation data
K_POS = 10
K_VEL = 10
DT = 1e-2
FN_WITH_FWD_SIM = "result_2_LINK_multiple_scenarios_corrected_with_fwd_sim.csv"
FP_WITH_FWD_SIM = os.path.join(FP_FOLDER_OUTPUT, FN_WITH_FWD_SIM)
df_fwd_sim = add_fwd_simulation(df_csv, MAX_WORKERS, DT, TIMEOUT)

df_fwd_sim.to_csv(FP_WITH_FWD_SIM, index=False)

print("Finished adding forward simulation data.")

# then run aghf_cheating_vs_croco_one_system.py