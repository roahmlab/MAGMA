# 1 to 5l ink pendulum crocoddyl solution on precomputed initial and final conditions
# that correspond to the lower half plane
# we forward simulate open loop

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

weight_u = 1
weight_x = 0
weight_xf_vec = [1e2, 1e3, 1e4, 1e5, 1e6]
dt_vec = [1e-2, 1e-3, 1e-4]
n_links_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}

N_list = [1, 2, 3, 4, 5]


max_N = max(N_list)
t_final = 2.0
ic_type = "line"
p = 15 # used to generate the initial guess only
# parameters for the controller
k_pos = 0
k_vel = 0

column_names = ['weight_xf', 'dt', 'u_sq_soln', 't_solve'] + \
    [f"abs_diff_q_{ii+1}" for ii in range(max_N)] \
    + [f"abs_diff_qd_{ii+1}" for ii in range(max_N)] \
    + ["u_sq_real"]

n_total = len(list(product(weight_xf_vec, dt_vec, cases_list, N_list)))

# Containers for the results
weight_xf_cont = np.zeros( (n_total, 1) )
u_sq_soln_vec = np.zeros( (n_total, 1) )
u_sq_real_vec = np.zeros( (n_total, 1) )
t_solve_vec = np.zeros( (n_total, 1) )
abs_dif_q = np.zeros( (n_total, max_N) )
abs_dif_qd = np.zeros( (n_total, max_N) )
dt_vec_cont = np.zeros( (n_total, 1) )
Xf_str_cont = []

iter = 0
for cases_idx, weight_xf, dt, N in product(cases_list, weight_xf_vec, dt_vec, N_list):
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
    solution, u_sq_real = run_fwd_simulation_controller(U, X, k_pos, k_vel, fp_urdf, t_final, dt, num_times, X0)

    # Get the absolute difference in the final state between the croco integrated solution and the BC
    # ipdb.set_trace()
    dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )

    # update containers
    weight_xf_cont[iter, 0] = weight_xf
    dt_vec_cont[iter, 0] = dt
    u_sq_soln_vec[iter, 0] = u_sq
    t_solve_vec[iter, 0] = t_solve
    abs_dif_q[iter, 0: N] = dif_fin_state[0 : N]
    abs_dif_qd[iter, 0 : N] = dif_fin_state[ N : ]
    u_sq_real_vec[iter, 0] = u_sq_real
    Xf_str_cont.append(str(Xf))
    iter += 1    

# make the dataframe
values_df = np.hstack((weight_xf_cont, dt_vec_cont, u_sq_soln_vec, t_solve_vec, abs_dif_q, abs_dif_qd, u_sq_real_vec))
df = pd.DataFrame(values_df, columns=column_names)
# add a column to the dataframe with Xf
df['xf'] = Xf_str_cont
# Xf_str_cont

df.to_csv(f"storage_csv/data_1link_5link_unconstrained_lower_half_plane_croco_fwd-ic_type=line.csv", index=False)