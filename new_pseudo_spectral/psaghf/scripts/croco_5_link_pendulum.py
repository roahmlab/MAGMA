"""
Run analysis on results from crocoddyyl on the 5link swingup problem.
We are interested in the actual u^2 required.
"""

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

# fp_aghf = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# fp_aghf = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# fp_aghf = os.path.join(os.getcwd(),"storage/5pend_largest_search_space/name=grid-search-pendulum-5-LINK-lowacc-p=5-s_max=100-k=100.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=6.283141613006592-fn_urdf=pen-5.urdf.pkl")
fp_aghf = os.path.join(os.getcwd(), "storage/1_5_pend_gs_BIG", 'name=grid-search-pendulums-p=9-s_max=100-k=10000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=1-t_solve=0.08499979972839355-fn_urdf=pen-1.urdf.pkl')
# fp_pickle = os.path.join(os.getcwd(), "temp_storage_croco", "expe_pendulum_swingup_small_batch", 
#                          "ps-aghf_n-links=5-trail=1-dt=0.01.pkl")

#line below assumes you run this script from AGHF/new_pseudo_spectral/psaghf
# fp_pickle = os.path.join(os.getcwd(), "../../AGHF_comparisons/Crocoddyl/storage_5link/",
#                          "ps-aghf_n-links=5-trail=1-dt=0.01.pkl")
fp_pickle = '/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/1_5_cone_hlp_swing/ps-aghf_n-links=1-ic_type=line-dt=0.0001-idx=9-p=18-weight_xf=1000000.pkl'
result_dict = load_from_pickle(fp_pickle)

x0 = result_dict['x0']
X_spec_t = result_dict['X']
U_sol = result_dict['U']
# concatenate the last row of U_sol to U_sol
U_sol = np.concatenate((U_sol, U_sol[-1, :].reshape(1, -1)), axis=0)

dt = result_dict['dt']
num_points = int((2 / dt) + 1) 
t = np.linspace(-1, 1, num_points) 

t_simul = [ t[0], t[-1] ]
k_pos = 10
k_vel = 10
post_aghf = PostAghf(fp_aghf)

lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t, post_aghf.model, X_spec_t, t, k_pos,
                                           k_vel)

x0 = post_aghf.X0

# ipdb.set_trace()

solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t)

# Plot all states (q,)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
if not isinstance(axs, list):
    axs = [axs]
for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
    ax.plot(t, X_spec_t[:, ii], label=f'AGHF solution q_{ii+1}')
    # ax.set_title(f'q {ii+1}')
    ax.legend()
plt.tight_layout()

# Plot all velocities (qd)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
if not isinstance(axs, list):
    axs = [axs]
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

norm_u_croco = np.sum(U_sol * U_sol, axis=1)
u_sq_croco = dt * np.sum(norm_u_croco)
print("u_sq_croco: ", u_sq_croco)
print("u_sq_real: ", u_sq_real)

ipdb.set_trace()
plt.show()
