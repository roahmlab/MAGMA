# import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.utils import load_csv_obs_scenario
from ps_aghf.boxes import Boxes
# from ps_aghf.aghf import Aghf

import math

from ipdb import set_trace
import numpy as np
import matplotlib.pyplot as plt
import os
import pinocchio as pin
from scipy.io import savemat, loadmat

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


BUFFER_RADIUS = 0.05

scenario_idx = 5
# scenario_idx = 3
# 1, 6 , 11

base_dir  = os.path.join(os.path.dirname(__file__), "..","..")

folder_scenarios = os.path.abspath( os.path.join( base_dir, "AGHF_comparisons/sparrows_scenarios" ) )
# fp_urdf = os.path.abspath( os.path.join( base_dir, "urdfs/kinova-gen3/kinova.urdf" ) )
fp_scene = f'{folder_scenarios}/scene_{str(scenario_idx).zfill(3)}.csv' # Zero-pad scenario_idx to 3 digits
fp_spheres = f'{folder_scenarios}/sph_approx_sc_4.mat'
fp_urdf = os.path.abspath(os.path.join(os.path.join(os.path.dirname(__file__), ".."), "urdfs/kinova-gen3/kinova.urdf"))

# obs_mat_values_spheres = loadmat(fp_spheres)['obs_mat'].astype(dtype=np.double, order='F').T
# obs_mat_values_spheres = obs_mat_values_spheres.astype(dtype=np.double, order='F')
boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)

# Artificially only consider obstacle #10
# boxes.obstacle_centers = [boxes.obstacle_centers[10]]
# boxes.obstacle_dimensions = [boxes.obstacle_dimensions[10]]
# boxes.obstacle_rotations = [boxes.obstacle_rotations[10]]
# boxes.n_obs = 1

obs_mat_values_spheres = boxes.get_sphere_over_approximation().astype(dtype=np.double, order='F')

# ipdb.set_trace()

# Common parameters for ph1/ph2
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "kinova-obstacles"  # Name of the run
dt = 1e-2  # Time step size for integrating the u^2
N = 7  # Number of links (joint angles dimension)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
scenario_name = "dummy"
joint_spheres = [BUFFER_RADIUS] * N
p = 5
do_plot = False

# # Parameters scenario 1
# #Parameters for phase 1
# k_1 = 1e4  # Penalty parameter
# # Set up constraint hyper-parameters
# k_cons_1 = 1e4
# c_cons_1 = 200
# s_max_1 = 100  # Maximum value of s
# cons_flag_1 = [1, 0, 0, 0, 0, 0, 0]
# # Parameters for phase 2
# k_2 = 1e4
# k_cons_2 = 1e7
# c_cons_2 = 200
# s_max_2 = 10
# cons_flag_2 = [0, 0, 0, 0, 0, 0, 1]
# scaling_obs = 1

# # Parameters scenario 4
# Parameters for phase 1
# k_1 = 1e4  # Penalty parameter
# # Set up constraint hyper-parameters
# k_cons_1 = 1e4
# c_cons_1 = 200
# s_max_1 = 100  # Maximum value of s
# cons_flag_1 = [1, 1, 1, 0, 0, 0, 0]

# Parameters for phase 1
# k_cons_2 = 1e3
k_1 = 0
# k_cons_1 = 1e2 # for scenario 1
k_cons_1 = 1e3
c_cons_1 = 200
s_max_1 = 1
cons_flag_1 = [0, 0, 0, 0, 0, 0, 1]
scaling_obs = 1.0

# Parameters for phase 2
k_2 = 1e4
k_cons_2 = 1e6
c_cons_2 = 200
s_max_2 = 1
cons_flag_2 = [0, 0, 0, 0, 0, 0, 1]
scaling_obs = 1.0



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


# Set up initial and final
q_start = boxes.q_start.reshape(N)
q_end = boxes.q_goal.reshape(N)
qd_start = boxes.q_start * 0.0
qd_end = boxes.q_start * 0.0
X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F').reshape(-1, 1)
Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F').reshape(-1, 1)


# print("Parameters: Phase 1 ")
# print("p: ", p)
# print("s_max: ", s_max_1)
# print("k: ", k_1)
# print("c_cons: ", c_cons_1)
# print("k_cons: ", k_cons_1)

# ipdb.set_trace()
# pset_ph1 = ParameterSetActivated(p, N, X0, Xf, run_name, s_max_1, k_1, abs_tol, rel_tol, method_name, max_steps, 
#                  ns_points, j_type, fp_urdf, cons_flag_1, scenario_name,
#                  min_acc_val=None, IC_type=None,
#                  c_cons_obs=c_cons_1, k_cons_obs=k_cons_1 * scaling_obs, obs_mat=obs_mat_values_spheres, 
#                  c_cons_state=c_cons_1, k_cons_state=k_cons_1, x_lower_state=x_lower_state, x_upper_state=x_upper_state,
#                  c_cons_input=c_cons_1, k_cons_input=k_cons_1, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
#                  c_cons_input_endpoint=None, k_cons_input_endpoint=None, u_lower_input_endpoint=None, 
#                  u_upper_input_endpoint=None,
#                  c_cons_contact=None, k_cons_contact=None, 
#                  k_cons_traj_tracking=None,
#                  time_scaling_factor=1.0,
#                  q_traj=None,
#                  boxes=None, k_cons_box=None, c_cons_box=None, joint_spheres=None)

pset_ph1 = ParameterSetActivated(p, N, X0, Xf, run_name, s_max_1, k_1, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, cons_flag_1, scenario_name,
                 min_acc_val=None, IC_type=None,
                 c_cons_obs=None, k_cons_obs=None, obs_mat=None, 
                 c_cons_state=c_cons_1, k_cons_state=k_cons_1, x_lower_state=x_lower_state, x_upper_state=x_upper_state,
                 c_cons_input=c_cons_1, k_cons_input=k_cons_1, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                 c_cons_input_endpoint=None, k_cons_input_endpoint=None, u_lower_input_endpoint=None, 
                 u_upper_input_endpoint=None,
                 c_cons_contact=None, k_cons_contact=None, 
                 k_cons_traj_tracking=None,
                 time_scaling_factor=1.0,
                 q_traj=None,
                 boxes=boxes, k_cons_box=k_cons_1, c_cons_box=c_cons_1, joint_spheres=joint_spheres)

pset_ph2 = ParameterSetActivated(p, N, X0, Xf, run_name, s_max_2, k_2, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, cons_flag_2, scenario_name,
                 min_acc_val=None, IC_type=None,
                 c_cons_obs=None, k_cons_obs=None, obs_mat=None, 
                 c_cons_state=c_cons_2, k_cons_state=k_cons_2, x_lower_state=x_lower_state, x_upper_state=x_upper_state,
                 c_cons_input=c_cons_2, k_cons_input=k_cons_2, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                 c_cons_input_endpoint=None, k_cons_input_endpoint=None, u_lower_input_endpoint=None, 
                 u_upper_input_endpoint=None,
                 c_cons_contact=None, k_cons_contact=None, 
                 k_cons_traj_tracking=None,
                 time_scaling_factor=1.0,
                 q_traj=None,
                 boxes=boxes, k_cons_box=k_cons_2, c_cons_box=c_cons_2, joint_spheres=joint_spheres)


exp = Experiment(pset_ph2, 100, False, ".", pset_ph1)
# result = exp.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=True, skip_ph1=False, force_ph2=True)
result = exp.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=True, skip_ph1=False, force_ph2=False)
# result = exp.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=False, skip_ph1=False, force_ph2=True)

print(f"Finished solving in: {result.t_solve} seconds.")

# Do post processing of AGHF solution to see evolution of things along s
sol = result.sol
post_aghf = PostAghf(result)

#### checking the initial traj
ps_values_ini = pset_ph2.init_ps_values
ps_values_post_p1 = sol[0, :]
ps_values_fin = sol[-1, :]

Xi_aghh_soln = post_aghf.encode(ps_values_fin)

# t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

# Do post processing of AGHF solution to see evolution of things along s
sol = result.sol
post_aghf = PostAghf(result)

# Obtain the final solution
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1))

# Compute u_sq of the aghf solution
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# ipdb.set_trace()

# Forward simulate the AGHF solution
k_pos = 100
k_vel = 100
method_name_int = 'BDF'  # RK45
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos, k_vel)
X0 = post_aghf.X0
t_simul = [t_interp[0], t_interp[-1]]
solution = solve_ivp(lam_ode, t_simul, X0.squeeze(), method=method_name_int, t_eval=t_interp)

U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                 post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)

# Calculate number of rows needed
num_cols = 4
num_rows = math.ceil(post_aghf.N / num_cols)

# Verify constraint satisfaction
q = solution.y[:N, :].T.astype(dtype=np.double, order='F')
qd = solution.y[N:, :].T.astype(dtype=np.double, order='F')
qdd_fake = (qd * 0.0).astype(dtype=np.double, order='F')
# aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, result.k, result.j_type, result.pset.D, result.pset.D2, use_jacobian=False)
# flag = aghf_wrapper.constraints_checker_beta(q, qd, U_actual.astype(dtype=np.double, order='F'), qdd_fake)
flag_obs, flag_state, flag_input, flag_boxes = exp.check_fwd_sim_traj(pset_ph2, 
                                                                      q.astype(dtype=np.double, order='F'),
                                                                      qd.astype(dtype=np.double, order='F'),
                                                                      qdd.astype(dtype=np.double, order='F'),
                                                                      U_actual.astype(dtype=np.double, order='F'))
flag = flag_obs and flag_state and flag_input and flag_boxes

print("Constraint satisfaction: ", flag)

if do_plot:
    # Plot all trajectories (q)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

    # Plot all velocities (qd)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        ax = axs[ii]
        idx = ii + post_aghf.N  # Adjusted index for the second set of trajectories
        ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

    # Plot u at each joint
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
        ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
        ax.legend()
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    # plt.show()
    
norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
print("u^2 real when using a controller: ", u_sq_real)

# Obtain the inf norm
x_right_sol = solution.y[:, -1].reshape(-1, 1)
dif_bc = Xf - x_right_sol
dif_pos = Xf[:N, 0] - x_right_sol[:N, 0]
dif_vel = Xf[N:, 0] - x_right_sol[N:, 0]

# Get the norms of the dynamics violation
inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

print("Inf norm all: ", inf_norm_all)
print("Inf norm pos: ", inf_norm_pos)
print("Inf norm vel: ", inf_norm_vel)
print(f"Finished solving in: {result.t_solve} seconds.")

save_file = True
data_mat = {
    "q_traj": solution.y[0:N, :],
    "solution_y": solution.y,
    "solution_t": solution.t,
    "U_sol": U_sol,
    "U_actual": U_actual,
    "fp_scene": fp_scene,
    "Xi_aghh_soln": Xi_aghh_soln,
}

# fp_mat = os.path.join(os.getcwd(), "../test_scripts/kinova/temp_storage/kinova_test_sparrows.mat")
# savemat(fp_mat, data_mat)

plt.show()