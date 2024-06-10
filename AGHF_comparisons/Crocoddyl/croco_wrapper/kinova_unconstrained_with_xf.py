# Kinova unconstrained with a reduced number of worlds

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

weight_u = 1
weight_x = 0
weight_xf_vec = [1e2, 1e3, 1e4, 1e5, 1e6]
dt_vec = [1e-2, 1e-3, 1e-4]
robot_name = "kinova_gen3"
t_final = 2.0
ic_type = "line"
p = 15 # used to generate the initial guess only
# parameters for the controller
k_pos = 10
k_vel = 10
N = 7

WORLD_INDICES = [80, 27, 90, 40, 92, 15, 1, 54, 19, 91, 49, 45]
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )

n_total = len(list(product(WORLD_INDICES, weight_xf_vec, dt_vec)))

FP_URDF = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/kinova.urdf")


# Containers for the results
weight_xf_cont = np.zeros( (n_total, 1) )
u_sq_soln_vec = np.zeros( (n_total, 1) )
u_sq_real_vec = np.zeros( (n_total, 1) )
t_solve_vec = np.zeros( (n_total, 1) )
abs_dif_q = np.zeros( (n_total, N) )
abs_dif_qd = np.zeros( (n_total, N) )
dt_vec_cont = np.zeros( (n_total, 1) )
world_idx_vec = np.zeros( (n_total, 1 ) )

column_names = ['weight_xf', 'dt', 'u_sq_soln', 't_solve'] + \
    [f"abs_diff_q_{ii+1}" for ii in range(N)] \
    + [f"abs_diff_qd_{ii+1}" for ii in range(N)] \
    + ["u_sq_real", "world_idx"]

iter = 0
for world_idx, weight_xf, dt in product(WORLD_INDICES, weight_xf_vec, dt_vec):
    print(f"{iter+1} / {n_total}")
    fp_mat = os.path.join(FOLDER_SCENARIOS, f"world_{world_idx}.mat")
    data = loadmat(fp_mat)
    q_start = data['start'] # (7, 1)
    qd_start = data['goal']
    NB = q_start.shape[0]
    # X0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) ).squeeze().astype(dtype=np.double, order='F')
    # Xf = np.concatenate( ( qd_start, np.zeros(shape=(NB, 1)) ) ).squeeze().astype(dtype=np.double, order='F')
    X0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) )
    Xf = np.concatenate( ( qd_start, np.zeros(shape=(NB, 1)) ) )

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
    solution, u_sq_real = run_fwd_simulation_controller(U, X, k_pos, k_vel, FP_URDF, t_final, dt, num_times, X0)

    # Get the absolute difference in the final state between the croco integrated solution and the BC
    dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )

    # update containers
    weight_xf_cont[iter, 0] = weight_xf
    dt_vec_cont[iter, 0] = dt
    u_sq_soln_vec[iter, 0] = u_sq
    t_solve_vec[iter, 0] = t_solve
    abs_dif_q[iter, :] = dif_fin_state[0 : N]
    abs_dif_qd[iter, :] = dif_fin_state[ N : ]
    u_sq_real_vec[iter, 0] = u_sq_real
    world_idx_vec[iter, 0] = world_idx

    iter += 1

# make the dataframe
values_df = np.hstack((weight_xf_cont, dt_vec_cont, u_sq_soln_vec, t_solve_vec, abs_dif_q, abs_dif_qd, u_sq_real_vec, world_idx_vec))
df = pd.DataFrame(values_df, columns=column_names)

df.to_csv(f"storage_csv/data_kinova_unconstrained_croco_fwd-ic_type=line.csv", index=False)
    