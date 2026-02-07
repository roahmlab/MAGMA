"""
Solve the 1 link pendulum using croco's solution as IC (also called initial trajectory).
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
from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.control_extraction import compute_u_matrix_static
from scipy.integrate import solve_ivp


import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import pinocchio as pin

# filepath to croco solution for 1 link,  low error
N = 1
ic_type = "line"
dt = 0.0001
idx_type = 9
p_croco = 18
weight_xf = 1000000

fn_store = f"ps-aghf_n-links={N}-ic_type={ic_type}-dt={dt}-idx={idx_type}-p={p_croco}-weight_xf={weight_xf}.pkl"
folder_croco = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/1_5_cone_hlp_swing"
fp_croco = os.path.join(folder_croco, fn_store)

data_croco = load_from_pickle(fp_croco)

X_croco = data_croco['X']
X0_croco = data_croco['x0']
Xf_croco = data_croco['xf']
U_croco = data_croco['U']
dt_croco = data_croco['dt']

t_croco = np.linspace(-1, 1, X_croco.shape[0])
t_u = np.linspace(-1, 1, X_croco.shape[0]-1)

# Parameters for the aghf
p_aghf = 11 # 15 also looks similar enough
N_aghf = 1
X0 = X0_croco.copy()
Xf = Xf_croco.copy()
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
method_name = "cvode"
max_steps = 1e8
ns_points = int(25)
timeout = 100
k = 1e2
s_max = 1
name = "aghf"
rel_tol = 1e-4
abs_tol = 1e-4

pset = ParameterSetBase(p=p_aghf, N=N, X0=X0, Xf=Xf, name=name, s_max=s_max, k=k, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf)
X_interp = interpolate_matrix(X_croco, t_croco, pset.cheb_t)
# Override initial values with croco's
pset.init_ps_values = pset.decode(X_interp)

ipdb.set_trace()

t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )
q_ini, qd_ini, qdd_ini = pset.get_q_qd_qdd(pset.init_ps_values, t_interp)
model = pin.buildModelFromUrdf(pset.fp_urdf)
tau = compute_u_matrix_static(q_ini, qd_ini, qdd_ini, model)
u_sq_aghf_ini = np.sum(tau * tau) * dt
ipdb.set_trace()
u_sq_croco_sol = np.sum(U_croco * U_croco) * dt_croco

# norm_u_real = np.sum(tau * tau, axis=1)
# u_sq = dt * np.sum(norm_u_real)


# Now solve the AGHF
result = Experiment.run_single_static(pset=pset, timeout=timeout)
sol = result.sol
print(f"Solve time: {result.t_solve} seconds.")
post_aghf = PostAghf(result)

action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
               u_sq_vec, real_s_span, Q_mat_1, Qd_mat_1, Qdd_mat_1, U_mat_1 = \
                post_aghf.compute_along_s(dt, sol)
U_fin_aghf = U_mat_1[-1, : - 1, 0]
u_sq_aghf_soln = dt * np.sum(U_fin_aghf * U_fin_aghf)
print("u^2 of the initial condition: ", u_sq_aghf_ini)
print("u^2 of the crocoddyl solution: ", u_sq_croco_sol)
print("u^2 of the AGHF solution: ", u_sq_aghf_soln)

# plot the crocoddyl solution
fig, axs = plt.subplots(2*N, 1, figsize=(10, 6))
axs[0].plot(t_croco, X_croco[:, 0], label='q_1 CROCO')
axs[0].plot(t_croco, q_ini[:, 0], label='q_1 Poly fit to croco solution')
axs[0].plot(t_croco, Q_mat_1[-1, :, 0], label='q_1 AGHF solution that used croco as IC')

axs[1].plot(t_croco, X_croco[:, 1], label='qd_1 CROCO')
axs[1].plot(t_croco, qd_ini[:, 0], label='qd_1 Poly fit to croco solution')
axs[1].plot(t_croco, Qd_mat_1[-1, :, 0], label='qd_1 AGHF solution that used croco as IC')

# show label
axs[0].legend()
axs[1].legend()

# Plot quantities along the s span
fig, axs = plt.subplots(4, 1, figsize=(10, 6))
axs[0].plot(real_s_span, action_functional_vec, label='Action functional')

# plot the control signal
fig, ax = plt.subplots(1, 1, figsize=(10, 6))
ax.plot(t_u, U_croco, label='U_croco')
ax.plot(t_u, tau[:-1], label='U resultant from the poly fit to the trajectories')
ax.plot(t_u, U_mat_1[-1, : - 1, 0], label='U AGHF solution that used croco as IC')
ax.legend()

# make the x log scale
axs[0].set_xscale('log')
axs[1].plot(real_s_span, vel_dif_vec, label='Velocity difference')
axs[1].set_xscale('log')
axs[2].plot(real_s_span, accel_dif_vec, label='Acceleration difference')
axs[2].set_xscale('log')
axs[3].plot(real_s_span, u_sq_vec, label='u_sq')
axs[3].set_xscale('log')
# show all legends
for ax in axs:
    ax.legend()
    ax.set_xlabel("s_span")


plt.show()
# ipdb.set_trace()