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
from scipy.io import loadmat

# copied from the csv
# weight_x = 1e-4
# weight_u = 1
# weight_xf = 1000000
weight_x = 1e-4
weight_u = 1e-4
weight_xf = 1
dt = 1e-4

trail_idx = 1
fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/kinova.urdf")
N = 7
t_final = 2.0
robot_name = "kinova_gen3"

# parameters for the controller
k_pos = 10
k_vel = 10

# parameters for the IC
p = 15
num_times = math.ceil(t_final / dt)
ic_type = "line"

# loading data from the scenario
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
# fp_mat = os.path.join(FOLDER_SCENARIOS, f"world_{world_idx}.mat")
# data = loadmat(fp_mat)
# q_start = data['start'] # (7, 1)
# q_end = data['goal']
# NB = q_start.shape[0]
# X0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) )
# Xf = np.concatenate( ( q_end, np.zeros(shape=(NB, 1)) ) )
fp_mat = os.path.join(FOLDER_SCENARIOS, f"trail_{trail_idx}.mat")
data = loadmat(fp_mat)
q_start = data['q'][0, :]
qd_start = data['q_d'][0, :]
q_end = data['q'][-1, :]
qd_end = data['q_d'][-1, :]
NB = 7
X0 = np.concatenate( ( q_start, qd_start) ).reshape((2*NB, 1))
Xf = np.concatenate( ( q_end, qd_end ) ).reshape((2*NB, 1))
# ipdb.set_trace()
# generate initial guess
init_xs, init_us = gen_init_guess(X0, Xf, ic_type, num_times + 1, N, p)

X, U, t_solve = run_croco(x0=X0, xf=Xf, weight_x=weight_x, weight_u=weight_u, 
                          weight_xf=weight_xf,
                       robot_name=robot_name, dt=dt,
                       N=num_times, init_xs=init_xs, init_us=init_us)
u_sq = np.sum(U**2) * dt
print("u_sq: ", u_sq)
print("t_solve: ", t_solve)

# Forward simulation
model = pin.buildModelFromUrdf(fp_urdf)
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


plt.show()
# ipdb.set_trace()