# load pickle
# get solution coefficients
# get solution for all time
# plot it

# Load results after running grid search for the kinova arm.
# For the last set of coefficients compute the action function and the norm of cout.
# Create a table with time_solve, norm_cout, k, s_max, abs_tol, rel_tol
import swifter
import os
import pickle
import concurrent.futures
import pandas as pd
import ipdb
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
import aghf_pybind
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
import aghf_pybind


def load_pickle(file_path):
    with open(file_path, 'rb') as f:
        data = pickle.load(f)
    return data

fp_folder = "/home/cesarch/repos/AGHF/pseudo_spectral/python/gs_v2"
fn_pickle = "t_solve:7.7783362865448-N:7-s_max:100.0-k:10000000.0-abs_tol:1e-14-rel_tol:1e-10-method_name:cvode-datetime:2024-01-22 22:50:11.839.pkl"
fp_pickle = os.path.join(fp_folder, fn_pickle)
dt = 1e-2

data = load_pickle(fp_pickle)

t = np.arange(-1, 1 + dt, dt)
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
x = np.vstack([xf.T, aps_helper, x0.T])
dx = np.dot(D, x)

final_coeffs = aps
aps_helper = np.reshape(final_coeffs, (N-1, NB * 2), 'F')
x = np.vstack([xf.T, aps_helper, x0.T])

result_traj = np.zeros(shape=(t.shape[0], 2*NB))
for ii in range(2 * NB):
    result_traj[:, ii] = q_mat @ cheb_interp(x[:, ii])

# do the plotting
num_states = result_traj.shape[1] // 2
q_states = result_traj[:, :num_states]
q_dot_states = result_traj[:, num_states:]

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
plt.show()

# ipdb.set_trace()
