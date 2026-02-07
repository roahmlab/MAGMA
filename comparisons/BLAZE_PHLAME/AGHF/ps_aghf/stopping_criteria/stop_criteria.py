# run aghf digit with a single obstacle

from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import interpolate_matrix
from scipy.integrate import solve_ivp
from ps_aghf.aghf import PostAghf
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.plotting import plot_along_s_span_from_vecs

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

import math

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy.io import savemat, loadmat




# Parameter for ParameterSetBase
p = 9  # Number of Chebyshev nodes
k = 1e4  # Penalty parameter
s_max = 0.01  # Maximum value of s

# ode solver settings
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "kinova-obstacles"  # Name of the run

dt = 1e-2  # Time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "..")

# Set up number of bodies and urdf file
N = 7  # Number of links (joint angles dimension)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/kinova-gen3/kinova.urdf"))

# Set up constraint hyper-parameters
k_cons = 1e6
c_cons = 100

# Parameters for Experiment
do_plot = True # choose whether to plot the results 
timeout = 200 
print_debug = False

# Setup scenarios to load obstacle data and initial and final positions from
FOLDER_SCENARIOS = os.path.abspath( os.path.join( base_dir, "scenarios/kinova_obstacles" ) )
SCENARIO_NAME = f"kinova_example_obstacles"
FP_SCENARIO_IDX = os.path.join(FOLDER_SCENARIOS, f"{SCENARIO_NAME}.mat")

# Load the scenario data and obstacle data
data_scenario = loadmat(FP_SCENARIO_IDX)
obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T
# obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double).T

# sphere = np.array([-0.2974, -0.1361, 0.5690, 0.09]).reshape(1, -1)
sphere = np.array([-0.3432, -0.0619, 0.5208, 0.09]).reshape(1, -1)
obs_mat[3, :] = sphere


# define state limit constraints
joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])

velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

x_lower_state = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_upper_state = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
# define input constraints
torque_limit_lower = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
torque_limit_upper = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')


# Setup the initial and final states
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

stop_criteria = {
    'value': 0.5,
    'type': "dx_ds",
}

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)
print("c_cons: ", c_cons)
print("k_cons: ", k_cons)
print("stop_criteria: ", stop_criteria)

pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([0, 1, 0, 0, 0, 0, 0]), scenario_name=SCENARIO_NAME, 
                                    c_cons_obs=c_cons, k_cons_obs=k_cons, obs_mat=obs_mat, 
                                    c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
                                    c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                                    q_traj=q_traj)

####################### stop criteria experiment start here #######################


experiment = Experiment(parameter_sets_ph2=[pset,], timeout=timeout, print_debug=False, folder_store="", parameter_sets_ph1=None, stop_criteria = stop_criteria)
# experiment = Experiment(parameter_sets_ph2=[pset,], timeout=timeout, print_debug=False, folder_store="", parameter_sets_ph1=None)
result = experiment.run_single(pset=pset, mode="general", use_jacobian=True, skip_ph1=False, force_ph2=True)
####################### stop criteria experiment end here #######################

print(f"Finished solving in: {result.t_solve} seconds.")

post_aghf = PostAghf(result)
sol = result.sol

action_functional_vec, barrier_vec, action_functional_with_barrier_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
    u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)

# breakpoint()

plot_along_s_span_from_vecs(action_functional_with_barrier_vec, vel_dif_vec, accel_dif_vec, 
    norm_dps_values_ds_vec, u_sq_vec, real_s_span)

best_idx_new = np.argmin(action_functional_with_barrier_vec)
best_s_new = real_s_span[best_idx_new]


best_id = np.argmin(u_sq_vec)
best_s = real_s_span[best_id]

breakpoint()
