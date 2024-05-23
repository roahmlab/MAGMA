# Simple example script to test that the AGHF works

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


import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
# import pinocchio as pin

# Parameters
# s_max = 100
s_max = 1
k = 1e5
p  = 15
abs_tol = 1e-4
rel_tol = 1e-4
timeout = 200
set_obstacles = False
print_debug = False
ns_points = int(1e2)
run_name = "simple-run"
method_name = "cvode"
max_steps = 1e8
dt = 1e-2 # for integrating the u2



N = 5
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

# N = 7
# j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi/2
# X0 = np.array([-1.0, -1.0, -1.0, -1.0,-1.0, -1.0, -1.0,  -2.48810803, 
#   0.17484752,   5.44867024, -10.67093101, 3.74048155,  -1.46462768,
#   2.42287559]).reshape(shape=(-1, 1), order='F')

Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi/2
# Xf = np.array([-4.66060394, -2.40998571,  6.21577519,  1.68012623, 
#   5.866344  , -2.22999715, -0.14888382, -3.10241871, -0.8535074 ,
#   -6.6003043 , -1.06186214,  3.59863419, -3.54590153,  3.28717275]).reshape(shape=(-1, 1), order='F')


# fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
# X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
# X0[0 : N, 0] = -np.pi / 2
# Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
# Xf[0 : N, 0] = np.pi / 2


pset = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf)

# Solving the AGHF without jacobian
# result = Experiment.run_single_static(pset=pset, timeout=timeout)
# Solving with the jacobian
result = Experiment.run_single_static(pset=pset, timeout=timeout, use_jacobian=True, print_debug=False)

print(f"Finished solving in: {result.t_solve} seconds.")
# raise
sol = result.sol
post_aghf = PostAghf(result) # This class has the functionality to compute things along the s-span


# Uncommnet this block to plot the quantities along the s-span
#### -------------- /#####
# action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
#                u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)

# plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec, 
#                                 norm_dps_values_ds_vec, u_sq_vec, real_s_span, Q_mat, 
#                                 Qd_mat, Qdd_mat, U_mat, result, post_aghf)
#### -------------- /#####

# Obtain the final solution
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )


# Compute u_sq of the aghf solution
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# raise

# Forward simulate the AGHF solution
k_pos = 10
k_vel = 10
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos,
                                           k_vel)
x0 = post_aghf.X0
t_simul = [ t_interp[0], t_interp[-1] ]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t_interp)


# Plot states (q, qd) comparing integrated solution and aghf solution
# Plot all states (q,)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
    ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
    ax.legend()
plt.tight_layout()

# Plot all velocities (qd)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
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
plt.show()