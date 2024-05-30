from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from scipy.integrate import solve_ivp

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os


# fp_pickle = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# s_query = 0.178864952905744

# fp_pickle = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=8-s_max=100-k=10000000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=16.527814388275146-fn_urdf=pen-5.urdf.pkl"
# s_query = 100

# fp_pickle = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=6-s_max=100-k=10000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=58.23267197608948-fn_urdf=pen-5.urdf.pkl"
# s_query = 5.09413801481639

# FOLDER_NAME ="/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs/"
# FOLDER_NAME ="/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs_test/"
FOLDER_NAME = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_unconstrained_worlds_gs/"

# fn_pickle = "name=grid-search-pendulum-1-to-5-LINKS-p=200-s_max=100-k=100.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=2-t_solve=43.393457889556885-fn_urdf=pen-2.urdf.pkl"
fn_pickle = "name=grid-search-kinova-single-world-p=16-s_max=100-k=500000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=1.4384651184082031-fn_urdf=kinova.urdf-scenario_idx=54.pkl"



fp_pickle = os.path.join(FOLDER_NAME, fn_pickle)
s_query = 100

dt = 1e-2
num_points = int((2 / dt) + 1) 
t = np.linspace(-1, 1, num_points) 

result = load_from_pickle(fp_pickle)

# NOTE: for pendulums
# fp_urdf = os.path.abspath(os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(result.N)}.urdf"))
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )

post_aghf = PostAghf(fp_pickle, fp_urdf)
sol = result.sol
num_trajectories = sol.shape[0]
s_span = result.s_span
real_s_span = s_span[ : num_trajectories]
idx = np.argmin( np.abs( real_s_span - s_query ) )
print("Actual s: ", real_s_span[idx])

ps_values = sol[idx, :]
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_spec_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)

# ipdb.set_trace()

t_simul = [ t[0], t[-1] ]
# k_pos = 10
# k_vel = 10
k_pos = 1
k_vel = 1

lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t, post_aghf.model, X_spec_t, t, k_pos,
                                           k_vel)
x0 = post_aghf.X0

solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t)

# Plot all states (q,)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
    ax.plot(t, X_spec_t[:, ii], label=f'AGHF solution q_{ii+1}')
    # ax.set_title(f'q {ii+1}')
    ax.legend()
plt.tight_layout()

# Plot all velocities (qd)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
for ii, ax in enumerate(axs):
    idx = ii + post_aghf.N  # Adjusted index for the second set of trajectories
    ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
    ax.plot(t, X_spec_t[:, idx], label=f'AGHF solution qd_{ii+1}')
    # ax.set_title(f'qd {idx+1}')
    ax.legend()
plt.tight_layout()



# get actual u
U_actual = np.zeros(shape=(t.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    print(f"{ii} / {solution.y.shape[1]}")
    U_actual[ii, :] = get_u_curr(t[ii], solution.y[:, ii], U_sol, t, 
                                 post_aghf.model, X_spec_t, t, k_pos, k_vel)
norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
print("u_sq_aghf: ", u_sq_aghf)
print("u_sq_real: ", u_sq_real)

# plot the actual U 
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
for ii, ax in enumerate(axs):
    ax.plot(t, U_sol[:, ii], label=f"u_{ii+1} extracted from the solution")
    ax.plot(t, U_actual[:, ii], label=f"u_{ii+1} controller")
    ax.legend()
plt.tight_layout()

# ipdb.set_trace()

ipdb.set_trace()

plt.show()
# ipdb.set_trace()
# ipdb.set_trace()
# q_fwd = solution.y[ : NB, :].T
# qd_fwd = solution.y[NB :, :].T