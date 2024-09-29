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

q_croco = X_croco[:, 0]
qd_croco = X_croco[:, 1]
qdd_croco = np.diff(qd_croco) / dt
qddd_croco = np.diff(qdd_croco) / dt

qdd_croco = np.concatenate( ( [ qdd_croco[0] ], qdd_croco ) )
qddd_croco = np.concatenate( ( [ qddd_croco[0], qddd_croco[0] ], qddd_croco ) )

fig, axs = plt.subplots(4, sharex=True)

# Plot each quantity and add legend for each plot
axs[0].plot(t_croco, q_croco, label='q')
axs[0].legend()
axs[1].plot(t_croco, qd_croco, label='qd')
axs[1].legend()
axs[2].plot(t_croco, qdd_croco, label='qdd')
axs[2].legend()
axs[3].plot(t_croco, qddd_croco, label='qddd')
axs[3].legend()

# Set title for the whole figure
fig.suptitle('Croco solution trajectory')

# Set common properties for all subplots
for ax in axs:
    ax.grid()

# Adjust layout
plt.tight_layout()

# u from an unverified long lost formula
u_formula = qdd_croco + np.cos(q_croco) * (9.81e+2/1e+2)
u_formula = u_formula[:-1]

# Compute control from Crocoddyl solution using rnea
model = pin.buildModelFromUrdf(pset.fp_urdf)

n_items = q_croco.shape[0] - 1
tau_rnea = np.zeros(n_items)
# ipdb.set_trace()
for ii in range(n_items):
    print(f"Computing control {ii} of {n_items}")
    temp = compute_u_matrix_static(q_croco[ii].reshape(-1, 1), qd_croco[ii].reshape(-1, 1), qdd_croco[ii].reshape(-1, 1), model)
    tau_rnea[ii] = temp[0][0]


fig, ax = plt.subplots()
ax.plot(t_u, u_formula, label='u using formula')
ax.plot(t_u, U_croco, label='U from croco solution')
ax.plot(t_u, tau_rnea, label='U from croco solution extracted using rnea')
ax.grid()
ax.legend()
fig.suptitle("Comparing u")

u_sq_formula = np.sum(u_formula * u_formula) * dt
print("usq formula: ", u_sq_formula)

ipdb.set_trace()

# Show the plot
plt.show()