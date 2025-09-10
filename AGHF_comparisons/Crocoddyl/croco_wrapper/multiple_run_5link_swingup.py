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
import pandas as pd
from itertools import product

# weight_x = 0
# weight_u = 1
# weight_xf = 1e5
# weight_x = 1e-2
# weight_u = 1e-3
# weight_xf = 1e3

# Parameters for run
# weight_x = 0
weight_u = 1
weight_x_vec = [0]
weight_xf_vec = [1e2, 1e3, 1e4, 1e5, 1e6]
dt_vec = [1e-2, 1e-3, 1e-4]
n_link_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}
N = 5
t_final = 2.0
robot_name = n_link_to_robot_name[N]
ic_type = "low_acc"
p = 15
X0 = np.zeros((2*N, 1))
Xf = np.zeros((2*N, 1))
X0[0] = -np.pi / 2
Xf[0] = np.pi / 2
U0 = np.zeros(shape=(N, 1)).astype(dtype=np.double, order='F')
Uf = np.zeros(shape=(N, 1)).astype(dtype=np.double, order='F')

# containers for the results
u_sq_soln_list = []
t_solve_list = []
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
weight_xf_list = []
dt_list = []
weight_x_list = []

for weight_xf, dt, weight_x in product(weight_xf_vec, dt_vec, weight_x_vec):
    print("#"*100)
    print(f"Running for weight_xf: {weight_xf}, dt: {dt}")
    num_times = math.ceil(t_final / dt)
    init_xs, init_us = gen_init_guess(X0, Xf, ic_type, num_times + 1, N, p)

    X, U, t_solve = run_croco(x0=X0, xf=Xf, weight_x=weight_x, weight_u=weight_u, 
                            weight_xf=weight_xf,
                        robot_name=robot_name, dt=dt,
                        N=num_times, init_xs=init_xs, init_us=init_us)
    u_sq = np.sum(U**2) * dt
    print("u_sq: ", u_sq)
    print("t_solve: ", t_solve)

    # Forward simulation
    fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
    model = pin.buildModelFromUrdf(fp_urdf)
    # t = np.linspace(0, t_final, num_times + 1)
    k_pos = 10
    k_vel = 10
    t_u = np.linspace(0, t_final-dt, num_times)
    t_x = np.linspace(0, t_final, num_times+1)

    lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U, t_u, model, 
                                            X, t_x, k_pos,
                                            k_vel)

    x0 = X0
    t_simul = [ t_x[0], t_x[-1] ]
    solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t_x)

    # Print absolute difference in the position states of the aghf integrated solution and xf
    dif_fin_state = np.abs(solution.y[:, -1] - Xf.squeeze())
    print("Abs diff (croco_int - Xf) ", dif_fin_state)
    print("avg abs diff: ", np.mean(dif_fin_state))

    # get actual u
    U_actual = np.zeros(shape=(t_u.shape[0], N))
    for ii in range(solution.y.shape[1]-1):
        # print(f"{ii} / {solution.y.shape[1]}")
        U_actual[ii, :] = get_u_curr(t_u[ii], solution.y[:, ii], U, t_u, 
                                    model, X, t_x, k_pos, k_vel)

    # norm_u_real = np.sum(U_actual * U_actual, axis=1)
    # u_sq_real = dt * np.sum(norm_u_real)
    u_sq_real = np.sum(U_actual**2) * dt
    print("u^2 real when using a controller: ", u_sq_real)

    u_sq_soln_list.append(u_sq)
    t_solve_list.append(t_solve)
    abs_diff_q_1_list.append(dif_fin_state[0])
    abs_diff_q_2_list.append(dif_fin_state[1])
    abs_diff_q_3_list.append(dif_fin_state[2])
    abs_diff_q_4_list.append(dif_fin_state[3])
    abs_diff_q_5_list.append(dif_fin_state[4])
    abs_diff_qd_1_list.append(dif_fin_state[5])
    abs_diff_qd_2_list.append(dif_fin_state[6])
    abs_diff_qd_3_list.append(dif_fin_state[7])
    abs_diff_qd_4_list.append(dif_fin_state[8])
    abs_diff_qd_5_list.append(dif_fin_state[9])
    u_sq_real_list.append(u_sq_real)
    weight_xf_list.append(weight_xf)
    dt_list.append(dt)
    weight_x_list.append(weight_x)

# create dataframe from the containers list
# the columns being weight_xf, dt, u_sq_soln, t_solv, abs_diff_q1, ..., abs_diff_qd_5, u_sq_real
df = pd.DataFrame({
    'weight_xf': weight_xf_list,
    'dt': dt_list,
    'u_sq_soln': u_sq_soln_list,
    't_solve': t_solve_list,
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
    'u_sq_real': u_sq_real_list,
    'weight_x': weight_x_list
})
df.to_csv(f"storage_csv/data_5link_croco_fwd-ic_type={ic_type}.csv", index=False)