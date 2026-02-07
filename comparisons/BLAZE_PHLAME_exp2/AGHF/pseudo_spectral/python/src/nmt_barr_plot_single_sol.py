import swifter
import os
import pickle
import concurrent.futures
import pandas as pd
import ipdb
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import get_q_func_q_mat
import pinocchio as pin
from utils.cheb import get_chebnodes_Ds
import numpy as np
import scipy.integrate as integrate
from aghf.pde import integrand_act_pino
from concurrent.futures import ProcessPoolExecutor
from tqdm import tqdm
from concurrent.futures import ProcessPoolExecutor, as_completed
import multiprocessing as mp
import os
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import time
import ipdb
import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import ipdb
import time
import ipdb
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf.aghf_pybind as aghf_pybind
from utils.cheb import get_resultant_trajectory
from utils.cheb import get_expanded_trajectory
from aghf.fwd_simulation import get_qdd
from aghf.fwd_simulation import ode_fwd_integrate
from aghf.fwd_simulation import extract_point_control
from scipy.integrate import solve_ivp
from scipy.io import savemat

def load_pickle(file_path):
    with open(file_path, 'rb') as f:
        data = pickle.load(f)
    return data


# fp_folder = "/home/cesarch/repos/AGHF/pseudo_spectral/python/gs_kinova_NMT_barr"
fp_folder = "/home/cesarch/repos/AGHF/pseudo_spectral/python/gs_kinova_NMT_barr/"
fn_pickle = r"t_solve:44.747355699539185-N:11-s_max:100-k:10000.0-abs_tol:1e-06-rel_tol:1e-10-method_name:cvode-datetime:2024-01-27 15:25:39.253.pkl"

fp_pickle = os.path.join(fp_folder, fn_pickle)
# This dt will be used to extract controls
data = load_pickle(fp_pickle)
# final_coeff = data[]
res_challen = {
    'aps': data['sol'][-1, :],
    'x0': data['x0'],
    'xf': data['xf'],
    'D': data['D'],
    'D2': data['D2'],
    'N': data['N'],
    's_max': data['s_max'],
    'NB': data['NB']
}
savemat("res_kinova_small_cout_debug.mat", res_challen)
ipdb.set_trace()



dt = 1e-2
num_points = int(2/dt) + 1
# t = np.arange(-1, 1 + dt/2, dt)
t = np.linspace(-1, 1, num_points)


N = data['N']
q_func, q_mat = get_q_func_q_mat(t, N)
fp_urdf = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
model = pin.buildModelFromUrdf(fp_urdf)
NB = data['NB']
k = data['k']
aps = data['sol'][-1, :].squeeze().astype(dtype=np.double, order='F')
x0 = data['x0'].astype(dtype=np.double, order='F')
xf = data['xf'].astype(dtype=np.double, order='F')
aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')
chebnodes, D, D2 = get_chebnodes_Ds(N)

# ps values
x = np.vstack([xf.T, aps_helper, x0.T])
dx = np.dot(D, x)

result_traj, q_states, q_dot_states = get_resultant_trajectory(aps, N, NB, x0, xf, t, q_mat)
num_states = result_traj.shape[1] // 2
# Create subplots with two rows and one column
fig, axs = plt.subplots(2, num_states, figsize=(15, 8), sharex=True)

# Plot q states in the first row
for i in range(num_states):
    axs[0, i].plot(t, q_states[:, i], label=f'q{i+1}')
    axs[0, i].set_ylabel(f'q{i+1}')
    axs[0, i].legend()
    axs[0, i].grid(True)

# Plot q_dot states in the second row
for i in range(num_states):
    axs[1, i].plot(t, q_dot_states[:, i], label=f'q_dot{i+1}', linestyle='dashed')
    axs[1, i].set_xlabel('Time')
    axs[1, i].set_ylabel(f'q_dot{i+1}')
    axs[1, i].legend()
    axs[1, i].grid(True)

plt.suptitle('Subplots of q and q_dot States Over Time')
plt.tight_layout()
plt.show(block=False)

# Extract controls
X_t, Xd_t = get_expanded_trajectory(x, dx, N, NB, t, q_mat)
U_real = np.zeros((NB, X_t.shape[1]))
U_all = np.zeros((2*NB, X_t.shape[1]))

print("Started extracting controls")

for ii in range(X_t.shape[1]):
    curr_x = X_t[:, ii] 
    curr_xd = Xd_t[:, ii]
    u_all, u_real = extract_point_control(curr_x, curr_xd, model)
    U_real[:, ii] = u_real
    U_all[:, ii] = u_all

fig, axs = plt.subplots(1, num_states, figsize=(15, 8), sharex=True)
for ii in range(num_states):
    axs[ii].plot(t, U_real[ii, :], label=f'u{ii+1}')
    axs[ii].set_ylabel(f'u{ii+1}')
    axs[ii].legend()
    axs[ii].grid(True)
plt.title("Extracted controls")
plt.tight_layout()
plt.show(block=False)

# Do forward simulation
t_simul = [-1, 1]
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_real, t, model)
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t)
q_fwd = solution.y[ : NB, :].T
qd_fwd = solution.y[NB :, :].T

# Plot the fwd integrated solution
# Plot q states in the first row
fig, axs = plt.subplots(2, num_states, figsize=(15, 8), sharex=True)
for i in range(num_states):
    axs[0, i].plot(t, q_fwd[:, i], label=f'q{i+1} FWD')
    axs[0, i].plot(t, q_states[:, i], label=f'q{i+1} SOLUTION')

    axs[0, i].set_ylabel(f'q{i+1}')
    axs[0, i].legend()
    axs[0, i].grid(True)

# Plot q_dot states in the second row
for i in range(num_states):
    axs[1, i].plot(t, qd_fwd[:, i], label=f'q_dot{i+1} FWD', linestyle='dashed')
    axs[1, i].plot(t, q_dot_states[:, i], label=f'q_dot{i+1} SOLN')
    axs[1, i].set_xlabel('Time')
    axs[1, i].set_ylabel(f'q_dot{i+1}')
    axs[1, i].legend()
    axs[1, i].grid(True)

plt.suptitle('FWD simulation: Subplots of q and q_dot States')
plt.tight_layout()
plt.show(block=False)

while plt.get_fignums():
    plt.pause(0.01)
ipdb.set_trace()


# get_qdd
# ode_fwd_integrate













