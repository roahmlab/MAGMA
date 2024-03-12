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

# weight_x = 0
# weight_u = 1
# weight_xf = 1e5
weight_x = 1e-2
weight_u = 1e-3
weight_xf = 1e3

dt = 1e-3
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
num_times = math.ceil(t_final / dt)
ic_type = "line"
p = 15

X0 = np.zeros((2*N, 1))
Xf = np.zeros((2*N, 1))
X0[0] = -np.pi / 2
Xf[0] = np.pi / 2
U0 = np.zeros(shape=(N, 1)).astype(dtype=np.double, order='F')
Uf = np.zeros(shape=(N, 1)).astype(dtype=np.double, order='F')

init_xs, init_us = gen_init_guess(X0, Xf, ic_type, num_times + 1, N, p)
# ipdb.set_trace()
# u_traj_length = int(t_final/dt)
# x_traj_length = u_traj_length + 1
# init_xs_arr = (np.linspace(X0, Xf,num=x_traj_length)).squeeze()
# init_us_arr = (np.linspace(U0, Uf, num=u_traj_length)).squeeze()
# init_xs = [init_xs_arr[i, :] for i in range(init_xs_arr.shape[0])]
# init_us = [init_us_arr[i, :] for i in range(init_us_arr.shape[0])]

X, U, t_solve = run_croco(x0=X0, xf=Xf, weight_x=weight_x, weight_u=weight_u, 
                          weight_xf=weight_xf,
                       robot_name=robot_name, dt=dt,
                       N=num_times, init_xs=init_xs, init_us=init_us)
# X, U, t_solve = run_croco(x0=X0, xf=Xf, weight_x=weight_x, weight_u=weight_u, 
#                           weight_xf=weight_xf,
#                        robot_name=robot_name, dt=dt,
#                        N=num_times, init_xs=None, init_us=None)
u_sq = np.sum(U**2) * dt
print("u_sq: ", u_sq)
# print("X0: ", X0.T)
# print("X0 soln", X[0, :])
# print("Xf: ", Xf.T)
# print("Xf soln", X[-1, :])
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


fig, axs = plt.subplots(N, 1, figsize=(10, 6*N))
for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
    ax.plot(t_x, X[:, ii], label=f'Croco solution q_{ii+1}')
    # add horizontal line for all time at value Xf[ii][0]
    ax.axhline(y=Xf[ii][0], color='r', linestyle='--', label=f'BC-right')
    ax.legend()
plt.tight_layout()

# now do the same but for joint velocities
fig, axs = plt.subplots(N, 1, figsize=(10, 6*N))
for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii+N, :], label=f'Integrated Trajectory, qd_{ii+1}')
    ax.plot(t_x, X[:, ii+N], label=f'Croco solution qd_{ii+1}')
    # add horizontal line for all time at value Xf[ii][0]
    ax.axhline(y=Xf[ii+N][0], color='r', linestyle='--', label=f'BC-right')
    ax.legend()

fig, axs = plt.subplots(N, 1, figsize=(10, 6*N))
for ii, ax in enumerate(axs):
    ax.plot(U_actual[:, ii], label=f'U_{ii+1} with controller')
    ax.plot(U[:, ii], label=f'U_{ii+1} Croco')
    ax.legend()
plt.tight_layout()

# ipdb.set_trace()


# plt.show()