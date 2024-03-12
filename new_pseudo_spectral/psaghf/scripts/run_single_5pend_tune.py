"""
Run, solve aghf for the 5link pendulum.
"""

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
from ps_aghf.plotting import plot_along_s_span_from_vecs

from collections.abc import Iterable

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import pinocchio as pin

# data that was used to run the 10 scenarios
FP_DATA_ICS = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_all_pendulum_easy_hard/pendulum_ic_easy_hard.pkl"
# Load the test cases
data = load_from_pickle(FP_DATA_ICS)

#---------- old best with minimizing acceleration
s_max = 100
k = 100
p = 10 # it was 5 in the csv
trial_idx = 1
N = 2

print("s_max: ", s_max)
print("k: ", k)
print("p: ", p)


abs_tol = 1e-4
rel_tol = 1e-4

timeout = 200
set_obstacles = False
print_debug = False
ns_points = int(1e2)
run_name = "single-5link-pendulum"
method_name = "cvode"
max_steps = 1e8
fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
dt = 1e-2
ic_type = "low_acc"

X0_mat = data[N][0]
Xf_mat = data[N][1]
X0 = X0_mat[:, trial_idx].reshape(-1, 1)
Xf = Xf_mat[:, trial_idx].reshape(-1, 1)
# X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
# X0[0] = -np.pi/2
# Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
# Xf[0] = np.pi/2

# X0 = np.array([[-2.07073383],
#  [-0.35125711],
#  [ 0.12929042],
#  [ 0.27571137],
#  [-0.27427786],
#  [ 0.        ],
#  [ 0.        ],
#  [ 0.        ],
#  [ 0.        ],
#  [ 0.        ]])

# Xf = np.array([[-1.22895403],
#  [-0.09712026],
#  [-0.40338622],
#  [-0.10223486],
#  [-0.2670857 ],
#  [ 0.        ],
#  [ 0.        ],
#  [ 0.        ],
#  [ 0.        ],
#  [ 0.        ]])


j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

pset = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf, IC_type=ic_type)

# adding state constraints
# state_constraints = {
#     'tau': 1e-2,
#     'lower': 5*np.array([-6, -6, -6, -6, -6, -25, -25, -25, -25, -25], dtype=np.double, order='F'),
#     'upper': 5*np.array([6, 6, 6, 6, 6, 25, 25, 25, 25, 25], dtype=np.double, order='F'),
# }
# ipdb.set_trace()

# result = Experiment.run_single_static(pset=pset, timeout=timeout, state_constraints=state_constraints)
# ipdb.set_trace()
result = Experiment.run_single_static(pset=pset, timeout=timeout)
sol = result.sol
post_aghf = PostAghf(result)
print(f"Finished solving in: {result.t_solve} seconds.")

# Uncomment this block to plot the quantities along the s-span
#### -------------- /#####
action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
               u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)

plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec, 
                                norm_dps_values_ds_vec, u_sq_vec, real_s_span, Q_mat, 
                                Qd_mat, Qdd_mat, U_mat, result, post_aghf)
#### -------------- /#####

print("final norm_dps_values_ds_vec: ", norm_dps_values_ds_vec[-1])

# We get the final solution of AGHF, i.e, the one at s = s_max
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

k_pos = 10
k_vel = 10
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos,
                                           k_vel)
x0 = post_aghf.X0
t_simul = [ t_interp[0], t_interp[-1] ]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t_interp)

# Plot all states (q,)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
if not isinstance(axs, Iterable):
    axs = [axs]

for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
    ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
    ax.legend()
plt.tight_layout()

# Plot all velocities (qd)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
if not isinstance(axs, Iterable):
    axs = [axs]

for ii, ax in enumerate(axs):
    idx = ii + post_aghf.N  # Adjusted index for the second set of trajectories
    ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
    ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
    ax.legend()
plt.tight_layout()

# get actual u
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    # print(f"{ii} / {solution.y.shape[1]}")
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                 post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
# print("u_sq_aghf: ", u_sq_aghf)
print("u^2 real when using a controller: ", u_sq_real)

# compute the abs difference between the final state of the forward simulation and Xf
# ipdb.set_trace()
print("abs-dif(fwd simul and Xf): ", np.abs(solution.y[:, -1] - Xf.squeeze()))
plt.show()
# ipdb.set_trace()