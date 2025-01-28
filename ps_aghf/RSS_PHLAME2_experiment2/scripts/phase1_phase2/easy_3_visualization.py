# This example shows how to use the ps_asghf to generate a trajectory 
# to move the double pendulum from some initial to final position while enforcing state constraints

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import math
from scipy.io import loadmat
import aghf_pybind

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedState
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import interpolate_matrix
from scipy.integrate import solve_ivp
from ps_aghf.plotting import plot_along_s_span_from_vecs
from scipy.io import savemat, loadmat

# Parameter for ParameterSetBase
p = 9 # Number of Chebyshev nodes
k = 1e4 # Penalty parameter
s_max = 10 # Maximum value of s
do_plot = True

# ode solver settings
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "kinova_obs" # Name of the run

dt = 1e-2 # time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "../../..")

# Set up number of bodies and initial and final states
N = 7  # Number of links (joint angles dimension)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/kinova-gen3/kinova.urdf"))

fp_data = os.path.join(base_dir, "scenarios/kinova_obstacles/test_easy_3.mat")
data = loadmat(fp_data)

# obs_mat = data["obs_mat_values"].astype(dtype=np.double, order='F').reshape(-1, 4)

obs_mat = data["obs_mat_values"].astype(dtype=np.double, order='F')
sphere = np.array([-0.5288, -0.0661, 0.5281, 0.09]).reshape(-1)
obs_mat[:, 3] = sphere
obs_mat_1 = obs_mat
obs_mat = obs_mat.reshape(-1, 4)


joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])

velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

# Setup state limits
x_lower_state = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_upper_state = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')

# Setup state limits
torque_limit_lower = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
torque_limit_upper = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')

q_traj = data["q_traj"]
qd_start = data["qd_start"]
qd_end = data["qd_end"]


X0 = np.concatenate((q_traj[0].reshape(N, 1), qd_start), axis=0).astype(dtype=np.double, order='F')
Xf = np.concatenate((q_traj[-2].reshape(N, 1), qd_end), axis=0).astype(dtype=np.double, order='F')

# Set up constraint hyper-parameters
k_cons = 1e6
c_cons = 100

# indicate what type of constraints are active
# cons_flag[0] = 1 if obstacle constraints are active
# cons_flag[1] = 1 if state constraints are active
# cons_flag[2] = 1 if input constraints are active
cons_flag=np.array([1, 1, 1, 0, 0, 0])

# Parameters for Experiment
timeout = 200
print_debug = False

pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=cons_flag, scenario_name=run_name, IC_type="straight_line_no_manifold", 
                                    obs_mat=obs_mat, c_cons_obs=c_cons, k_cons_obs=k_cons, c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
                                    c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper,
                                    c_cons_input_endpoint=c_cons, k_cons_input_endpoint=10, u_lower_input_endpoint=torque_limit_lower, u_upper_input_endpoint=torque_limit_upper)

# breakpoint()
# # Function for AGHF no phase1-phase2 (just phase2)
# result = Experiment.run_single_static(pset, timeout, mode="general")
# print(f"Finished solving in: {result.t_solve} seconds.")

x_ini_traj = pset.init_ps_values
x_ini_traj = pset.encode(x_ini_traj)[:, :N]
# breakpoint()

data_mat = {
    "q_traj": x_ini_traj.T,
    "obs_mat_values": obs_mat_1
}
fp_mat = os.path.join(os.getcwd(), "kinova_ini_traj_easy_3.mat")
breakpoint()
savemat(fp_mat, data_mat)