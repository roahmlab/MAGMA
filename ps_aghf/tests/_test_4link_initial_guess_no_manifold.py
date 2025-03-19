# Test the 4 link pendulum swingup problem with input constraints + boundaries
# with a better initial guess

import numpy as np
import os
import math
from scipy.io import loadmat
import matplotlib.pyplot as plt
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
import aghf_pybind


do_plot = True

# common parameter for both phases
p = 6
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
abs_tol = 1e-10
rel_tol = 1e-10
timeout = 60
print_debug = False
dt = 1e-2

# parameters phase 1
k_ph1 = 0
s_max_ph1 = 1e-4
# k_cons_ph1 = 1e4
k_cons_ph1 = 1
c_cons_ph1 = 50

# parameters phase 2

k_ph2 = 1e6
s_max_ph2 = 1
k_cons_ph2 = 1
c_cons_ph2 = 50


# folders
base_dir = os.path.join(os.path.dirname(__file__), "../../")
fp_folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios")
fp_urdfs = os.path.join(base_dir, "ps_aghf/urdfs/pendulums")

# number of links being tested - START LOOPING HERE
N = 4
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
scenario_name = f"scenario_pendulum_swingup_n_links={int(N)}"
scenario_file = os.path.join(fp_folder_scenarios, f"{scenario_name}.mat")
urdf_file = os.path.join(fp_urdfs, f"pen-{int(N)}.urdf")
data_scenario = loadmat(scenario_file)
run_name = f"{int(N)}link-pendulum-swingup-statecons-inputcons"

# get X
q_traj = data_scenario["q_traj"].astype(dtype=np.double, order='F')
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario["qd_start"].astype(dtype=np.double, order='F').reshape(N, 1) 
qd_end = data_scenario["qd_end"].astype(dtype=np.double, order='F').reshape(N, 1)
# breakpoint()
X0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F')
Xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F')

# state limits
x_max = data_scenario["x_max"].astype(dtype=np.double, order='F').reshape(2 * N, 1)

# input limits
u_max = np.array([150, 500, 200, 50]).reshape(-1, 1).astype(dtype=np.double, order='F')

# u_max = data_scenario["u_max"].astype(dtype=np.double, order='F').reshape(N, 1)
# constraints
cons_flag = np.array([0, 0, 1, 1, 0, 0, 0, 0])
# parameter set
pset_ph1 = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max_ph1, k=k_ph1, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                             max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=urdf_file, cons_flag=cons_flag, scenario_name=run_name, 
                             c_cons_state=c_cons_ph1, k_cons_state=k_cons_ph1, x_lower_state=-x_max, x_upper_state=x_max, 
                             c_cons_input=c_cons_ph1, k_cons_input=k_cons_ph1, u_lower_input=-u_max, u_upper_input=u_max,
                             c_cons_input_endpoint=c_cons_ph1, k_cons_input_endpoint=k_cons_ph1, u_lower_input_endpoint=-u_max, u_upper_input_endpoint=u_max,
                             IC_type="straight_line_no_manifold", min_acc_val=10)

pset_ph2 = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max_ph1, k=k_ph2, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                             max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=urdf_file, cons_flag=cons_flag, scenario_name=run_name, 
                             c_cons_state=c_cons_ph2, k_cons_state=k_cons_ph2, x_lower_state=-x_max, x_upper_state=x_max, 
                             c_cons_input=c_cons_ph2, k_cons_input=k_cons_ph2, u_lower_input=-u_max, u_upper_input=u_max,
                             c_cons_input_endpoint=c_cons_ph2, k_cons_input_endpoint=k_cons_ph2, u_lower_input_endpoint=-u_max, u_upper_input_endpoint=u_max,
                             IC_type="straight_line_no_manifold", min_acc_val=10)



result = Experiment.run_single_static_phase1_phase2(pset_ph2, timeout, mode="general", use_jacobian=True, print_debug=print_debug, pset_ph1=pset_ph1,
                                                    force_ph2=True)

# result = Experiment.run_single_static(pset_ph2, timeout, mode="general", use_jacobian=True, print_debug=print_debug)
print(f"Finished solving in: {result.t_solve} seconds.")
sol = result.sol
post_aghf = PostAghf(result)
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )
chebnodes = pset_ph1.cheb_t
# analyze initial trajectory
ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
X_ini = pset_ph1.encode(ps_values_ini)
Xd_ini = np.dot(pset_ph1.D, X_ini).astype(dtype=np.double, order='F')
X_fin = pset_ph1.encode(ps_values_fin)
Xd_fin = np.dot(pset_ph1.D, X_fin).astype(dtype=np.double, order='F')

print("\nchecking initial guess:")
aghf_wrapper = aghf_pybind.AghfPybindWrapper(pset_ph1.fp_urdf, pset_ph1.k, pset_ph1.j_type, pset_ph1.D, pset_ph1.D2, use_jacobian=False)
aghf_wrapper.set_activated_input_limits(pset_ph1.u_lower_input, pset_ph1.u_upper_input, pset_ph1.c_cons_input, pset_ph1.k_cons_input)
flag = aghf_wrapper.constraints_checker(X_ini, Xd_ini)

print("\nchecking final solution:")
flag = aghf_wrapper.constraints_checker(X_fin, Xd_fin)
q_nodes_ini, qd_nodes_ini, qdd_nodes_ini = post_aghf.get_q_qd_qdd(ps_values_ini, pset_ph1.cheb_t)
U_nodes_ini = post_aghf.compute_u_matrix(q_nodes_ini, qd_nodes_ini, qdd_nodes_ini)
q_nodes_fin, qd_nodes_fin, qdd_nodes_fin = post_aghf.get_q_qd_qdd(ps_values, pset_ph1.cheb_t)
U_nodes_fin = post_aghf.compute_u_matrix(q_nodes_fin, qd_nodes_fin, qdd_nodes_fin)

if (N == 1):
    U_nodes_ini = U_nodes_ini.reshape(-1, 1)
X_aghf_ini_t, _ = post_aghf.get_X_Xd_spec_t(ps_values_ini, t_interp)
# post processing: compute u^2
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
if (N == 1):
    U_sol = U_sol.reshape(-1, 1)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)
# post processing: forward simulate the AGHF solution
k_pos = 100
k_vel = 100
method_name_int = 'BDF'
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
x0 = post_aghf.X0
t_simul = [t_interp[0], t_interp[-1]]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=method_name_int, t_eval=t_interp)
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))
for ii in range(solution.y.shape[1]):
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
# post processing: plotting
if do_plot:
    num_cols = 4
    num_rows = math.ceil(post_aghf.N / num_cols)
    # plot initial u
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.scatter(chebnodes, U_nodes_ini[:, ii], label=f'initial u{ii}: extracted from AGHF solution')
        ax.legend()
        ax.axhline(y=-u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        ax.axhline(y=u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        for node in chebnodes:
            ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(f"initial_u_N={int(N)}_phase1_no_jac.png")
    # plt.show()
    #plot final u
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.scatter(chebnodes, U_nodes_fin[:, ii], label=f'final u{ii}: extracted from AGHF solution')
        ax.legend()
        ax.axhline(y=-u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        ax.axhline(y=u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        for node in chebnodes:
            ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.show()
    # plt.savefig(f"final_u_N={int(N)}_phase1_no_jac.png")