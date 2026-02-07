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
p = 10  # Number of Chebyshev nodes
k = 1e4  # Penalty parameter
s_max = 10  # Maximum value of s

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
k_cons = 1e4
k_cons_traj = 1e2
c_cons = 150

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
X0 = np.zeros(shape=(14, 1)).astype(dtype=np.double, order='F')
Xf = np.zeros(shape=(14, 1)).astype(dtype=np.double, order='F')
num_samples = p - 1
cheb_t = (Cheb(p, N, X0, Xf).cheb_t[1:-1] + 1) * np.pi
q_traj_ref = np.tile((1/2)*np.sin(cheb_t)[:, np.newaxis], (1, 7)).astype(dtype=np.double, order='F')

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)
print("c_cons: ", c_cons)
print("k_cons: ", k_cons)

pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, 
                             rel_tol=rel_tol, method_name=method_name,
                             max_steps=max_steps, ns_points=ns_points, j_type=j_type, 
                             fp_urdf=fp_urdf, cons_flag=np.array([0, 1, 1, 0, 0, 1, 0]),
                            c_cons_obs=c_cons, k_cons_obs=k_cons, obs_mat=obs_mat, 
                            scenario_name=SCENARIO_NAME, 
                            c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state,
                            x_upper_state=x_upper_state, 
                            c_cons_input=c_cons, k_cons_input=k_cons,
                            u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                            k_cons_traj=k_cons_traj, q_traj_ref=q_traj_ref)

experiment = Experiment([pset,], timeout, False, "")
result = experiment.run_single(pset=pset, mode="general", use_jacobian=True, skip_ph1=False, force_ph2=True)

print(f"Finished solving in: {result.t_solve} seconds.")

# Do post processing of AGHF solution to see evolution of things along s
sol = result.sol
post_aghf = PostAghf(result)

# Obtain the final solution
ps_values_init = sol[0, :]
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1))

# Compute u_sq of the aghf solution
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_init_t, _ = post_aghf.get_X_Xd_spec_t(ps_values_init, t_interp)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)

# Forward simulate the AGHF solution
k_pos = 100
k_vel = 100
method_name_int = 'BDF'  # RK45
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos, k_vel)
X0 = post_aghf.X0
t_simul = [t_interp[0], t_interp[-1]]
solution = solve_ivp(lam_ode, t_simul, X0.squeeze(), method=method_name_int, t_eval=t_interp)

# Get actual u
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                 post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)

# Calculate number of rows needed
num_cols = 4
num_rows = math.ceil(post_aghf.N / num_cols)

do_plot = True
if do_plot:
    # Plot all trajectories (q)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(Cheb(p, N, X0, Xf).cheb_t[1:-1], (1/2)*np.sin(cheb_t), 'o', label=f"ref traj q_{ii+1}")
        ax.plot(t_interp, X_init_t[:, ii], label=f'initial traj q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
        ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

plt.savefig(f"kinova_traj_tracking_k_cons_traj={k_cons_traj}.png")




