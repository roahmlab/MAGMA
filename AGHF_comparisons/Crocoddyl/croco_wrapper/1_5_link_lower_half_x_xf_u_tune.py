# lower half plane 1-5 links tuning (weight_x, weight_xf, weight_u

from run_urdf import run_croco
import numpy as np
import math
from run_urdf import gen_init_guess
import pinocchio as pin
import os
import ipdb
from scipy.interpolate import interp1d
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt
from fwd_sim import ode_fwd_integrate
from fwd_sim import get_u_curr
from fwd_sim import run_fwd_simulation_controller
import pandas as pd
from itertools import product
from scipy.io import loadmat

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import load_from_pickle


# Load the precomputed initial and final
fp_ics = os.path.abspath(os.path.join(os.getcwd(), "../../new_pseudo_spectral/psaghf/tuning_scripts/aux_data/lower_half_plane_1p_5p.pkl"))
data_pkl = load_from_pickle(fp_ics)
X0_mat = data_pkl['X0_mat']
Xf_mat = data_pkl['Xf_mat']
num_cases = X0_mat.shape[1]
cases_list = list(range(num_cases))

# Parameters
weight_u_vec = [1e-4, 1e-3, 1e-2]
weight_x_vec = [1e-4, 0]
weight_xf_vec = [1]

k_controller_vec = [0, 0.1, 1, 10]
n_links_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}

N_list = [1, 2, 3, 4, 5]
dt_vec = [1e-2, 1e-3, 1e-4]
#TODO NOTE
# N_list = [1,]
# dt_vec = [1e-1]


max_N = max(N_list)
t_final = 2.0
ic_type = "line"
p = 15 # used to generate the initial guess only
# parameters for the controller

column_names = ["N", "k_controller", "cases_idx", "weight_x", "weight_u", 'weight_xf', 'dt', 'u_sq_soln', 't_solve'] + \
    [f"abs_diff_q_{ii+1}" for ii in range(max_N)] \
    + [f"abs_diff_qd_{ii+1}" for ii in range(max_N)] \
    + ["u_sq_real", "inf_norm"]

n_total = len(list(product(weight_u_vec, weight_x_vec, weight_xf_vec, dt_vec, k_controller_vec, cases_list, N_list)))

# Containers for the results
weight_u_cont = np.zeros( (n_total, 1 ) )
weight_x_cont = np.zeros( (n_total, 1 ) )
weight_xf_cont = np.zeros( (n_total, 1) )
dt_vec_cont = np.zeros( (n_total, 1) )
k_controller_cont = np.zeros( (n_total, 1))
cases_idx_cont = np.zeros( (n_total, 1) )
N_cont = np.zeros((n_total, 1))
u_sq_soln_vec = np.zeros( (n_total, 1) )
u_sq_real_vec = np.zeros( (n_total, 1) )
t_solve_vec = np.zeros( (n_total, 1) )
abs_dif_q = np.zeros( (n_total, max_N) )
abs_dif_qd = np.zeros( (n_total, max_N) )
inf_norm_cont = np.zeros((n_total, 1))

Xf_str_cont = []

iter = 0

for weight_u, weight_x, weight_xf, dt, k_controller, cases_idx, N in product(weight_u_vec, weight_x_vec, weight_xf_vec, dt_vec, k_controller_vec, cases_list, N_list):
    print(f"{iter+1} / {n_total}")
    robot_name = n_links_to_robot_name[N]
    fp_urdf = os.path.abspath(os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{N}.urdf"))

    q0 = X0_mat[:N, cases_idx]
    qf = Xf_mat[:N, cases_idx]
    qd_0 = X0_mat[max_N : max_N + N, cases_idx]
    qd_f = Xf_mat[max_N : max_N + N, cases_idx]

    X0 = np.reshape(np.concatenate((q0, qd_0)), newshape=(2*N, 1), order='F')
    Xf = np.reshape(np.concatenate((qf, qd_f)), newshape=(2*N, 1), order='F')

    # Generate the initial guess
    num_times = math.ceil(t_final / dt)
    init_xs, init_us = gen_init_guess(X0, Xf, ic_type, num_times + 1, N, p)

    # solve croco and extract u^2
    X, U, t_solve = run_croco(x0=X0, xf=Xf, weight_x=weight_x, weight_u=weight_u, 
                            weight_xf=weight_xf,
                        robot_name=robot_name, dt=dt,
                        N=num_times, init_xs=init_xs, init_us=init_us)
    u_sq = np.sum(U**2) * dt

    # Forward simulate with controller and get actual u^2 produced by the controller
    solution, u_sq_real = run_fwd_simulation_controller(U, X, k_controller, k_controller, fp_urdf, t_final, dt, num_times, X0)

    # Get the absolute difference in the final state between the croco integrated solution and the BC
    # ipdb.set_trace()
    dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )
    curr_inf_norm = np.linalg.norm(solution.y[:, -1] - Xf.squeeze(), ord=np.inf)

    # update containers
    weight_xf_cont[iter, 0] = weight_xf
    dt_vec_cont[iter, 0] = dt
    u_sq_soln_vec[iter, 0] = u_sq
    t_solve_vec[iter, 0] = t_solve
    abs_dif_q[iter, 0: N] = dif_fin_state[0 : N]
    abs_dif_qd[iter, 0 : N] = dif_fin_state[ N : ]
    u_sq_real_vec[iter, 0] = u_sq_real
    Xf_str_cont.append(str(Xf))

    weight_u_cont[iter, 0] = weight_u
    weight_x_cont[iter, 0] = weight_x
    k_controller_cont[iter, 0] = k_controller
    cases_idx_cont[iter, 0] = cases_idx
    N_cont[iter, 0] = N
    inf_norm_cont[iter, 0] = curr_inf_norm

    iter += 1

# make the dataframe
values_df = np.hstack((N_cont, k_controller_cont, cases_idx_cont, weight_x_cont, weight_u_cont, weight_xf_cont, dt_vec_cont, u_sq_soln_vec, \
                       t_solve_vec, abs_dif_q, abs_dif_qd, u_sq_real_vec, inf_norm_cont))
df = pd.DataFrame(values_df, columns=column_names)

# add a column to the dataframe with Xf
df['xf'] = Xf_str_cont

df.to_csv(f"storage_csv/data_1_5_link_uncontrained_lower_half_plane_croco_gs_x_xf_u.csv", index=False)