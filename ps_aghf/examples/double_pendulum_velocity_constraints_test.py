# This example shows how to use the ps_asghf to generate a trajectory 
# to move the double pendulum from some initial to final position while enforcing state constraints

import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedState
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder

fp_data = os.path.join(os.getcwd(), "tests/matlab_files/data_double_pendulum_aghf_soln_state_constraints.mat")
data = loadmat(fp_data)
fp_urdf = os.path.abspath("../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
N = int(data['NB'][0][0])
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')        
p = int( data["N"][0][0] )

x0 = data["x0"].astype(dtype=np.double, order='F')
xf = data["xf"].astype(dtype=np.double, order='F')
s_span = data["s_span"].reshape(-1).astype(dtype=np.double, order='F')
k = data["K"][0][0]
c_cons = data["c_cons"][0][0]
chebnodes = data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
D = data["D"].astype(dtype=np.double, order='F')
D2 = data["D2"].astype(dtype=np.double, order='F')
k_cons = data["k_cons"][0][0]
x_max = data["x_max"].reshape(-1).astype(dtype=np.double, order='F')
aps = data["aps"].reshape(-1).astype(dtype=np.double, order='F')
q1_t = data["q1_t"].reshape(-1).astype(dtype=np.double, order='F')
q2_t = data["q2_t"].reshape(-1).astype(dtype=np.double, order='F')
q1d_t = data["q1d_t"].reshape(-1).astype(dtype=np.double, order='F')
q2d_t = data["q2d_t"].reshape(-1).astype(dtype=np.double, order='F')
dt = data["dt"][0][0]
t = data["t"].reshape(-1).astype(dtype=np.double, order='F')
abs_tol = data["abs_tol"][0][0]
rel_tol = data["rel_tol"][0][0]
init_ps_values = data["init_ps_values"].astype(dtype=np.double, order='F').reshape(-1)

method_name = "cvode"
max_steps = 1e5
ns_points = int(1e2)
X0 = np.reshape(x0, newshape=(2*N, 1), order='F')
Xf = np.reshape(xf, newshape=(2*N, 1), order='F')

# Parameters for Experiment
timeout = 60
print_debug = False
folder_store = "temp_store"
fp_folder_store = os.path.join(os.getcwd(), "tests", folder_store)
cleanup_folder(fp_folder_store)

pset = ParameterSetActivatedState(p, N, X0, Xf, "test", s_span[-1], 
                            k, abs_tol, rel_tol, method_name, 
                            max_steps, ns_points, j_type, fp_urdf,
                            c_cons, k_cons, -x_max, x_max)

# Override init_ps_values with the values used in matlab. This functionality should be moved
# to ParameterSetBase soon.
pset.init_ps_values = init_ps_values

res = Experiment.run_single_static(pset, timeout, mode="general")
print("Time solve: ", res.t_solve)
post_aghf = PostAghf(res)

ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
dt = dt
num_points = int((2 / dt) + 1)
t = np.linspace(-1, 1, num_points)

# q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t)
q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t)

## Plot q_fin, qd_fin in a 2x2 plot
fig, axs = plt.subplots(2, 2, sharex=True)  # 2x2 subplots sharing the x-axis
plt.xlabel("Time")
axs[0, 0].plot(t, q_fin[:, 0], label="python/c++")
axs[0, 0].plot(t, q1_t, label="matlab")
axs[0, 0].legend()
axs[0, 0].grid()
axs[0, 0].set_ylabel("q1")

axs[0, 1].plot(t, q_fin[:, 1], label="python/c++")
axs[0, 1].plot(t, q2_t, label="matlab")
axs[0, 1].legend()
axs[0, 1].grid()
axs[0, 1].set_ylabel("q2")

axs[1, 0].plot(t, qd_fin[:, 0], label="python/c++")
axs[1, 0].plot(t, q1d_t, label="matlab")
axs[1, 0].legend()
axs[1, 0].grid()
axs[1, 0].set_ylabel("q1 dot")

axs[1, 1].plot(t, qd_fin[:, 1])
axs[1, 1].plot(t, q2d_t, label="matlab")
axs[1, 1].legend()
axs[1, 1].grid()
axs[1, 1].set_ylabel("q2 dot")

plt.tight_layout()

plt.legend()
plt.show()

"""
We solve the AGHF for the double pendulum with state constraints activated, the barrier has the form
b_i(x) = k_cons * g_i(x)^2 * S(g_i(x)) 
where g_i(x) is an inequality constraint, and S(g_i(x)) is the step function(or activation function).
We use the parameters from matlab produced by the script "dp_state_constraints_gen_param.m"
and stored in the .mat file: "data_double_pendulum_aghf_soln_state_constraints.mat"
"""