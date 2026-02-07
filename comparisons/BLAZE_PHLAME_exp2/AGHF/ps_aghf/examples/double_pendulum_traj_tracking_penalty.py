# This example shows how to use the trajectory tracking for positions only.

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.parameter_set import ParameterSetPositionTracking
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder

# Parameter for ParameterSetBase
p = 11 # Number of Chebyshev nodes
k = 1e5 # Penalty parameter
s_max = 1 # Maximum value of s

# ode solver settings
abs_tol = 1e-10
rel_tol = 1e-10
method_name = "cvode"
max_steps = 1e5
ns_points = int(1e2)
run_name = "double-pendulum" # Name of the run

dt = 1e-2 # time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "..")

# Set up number of bodies and initial and final states
N = 2 # Number of links (joint angles dimension)
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')       
fp_urdf = os.path.join(base_dir, f"urdfs/pendulums/pen-{int(N)}.urdf")
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi/2
Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi/2

# Set up constraint hyper-parameters
k_cons = 1e10
c_cons = 50

# Set up trajectory
w_traj = 1
num_samples = p - 1
q_traj_ref = np.zeros(shape=(num_samples, N)).astype(dtype=np.double, order='F')
# q_traj_ref[:, 0] = np.arange(1, 11)

pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([0, 0, 0, 0, 0, 1, 0]), scenario_name="", 
                                    k_cons_traj=k_cons, q_traj_ref=q_traj_ref)
timeout = 10000

experiment = Experiment([pset,], timeout, False, "")
result = experiment.run_single(pset=pset, mode="general", use_jacobian=True, skip_ph1=False, force_ph2=True)
result_no_jac = experiment.run_single(pset=pset, mode="general", use_jacobian=False, skip_ph1=False, force_ph2=True)

# pset = ParameterSetPositionTracking(p, N, X0, Xf, run_name, s_max, k, 
#                                     abs_tol, rel_tol, method_name, max_steps,
#                                     ns_points, j_type, fp_urdf, c_cons, k_cons, 
#                                     q_traj_ref)
# timeout = 10000

# result = Experiment.run_single_static(pset, timeout, mode="general", use_jacobian=False)
print(f"Finished solving in: {result.t_solve} seconds.")

# Do post processing of AGHF solution to see evolution of things along s
post_aghf = PostAghf(result)
post_aghf_no_jac = PostAghf(result_no_jac)


ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
ps_values_fin_no_jac = post_aghf_no_jac.first_result.sol[-1, :].reshape(-1, 1)
diff = ps_values_fin - ps_values_fin_no_jac
breakpoint()
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

# q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t_interp)
q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t_interp)

## Plot q_fin, qd_fin in a 2x2 plot
fig, axs = plt.subplots(2, 2, sharex=True)  # 2x2 subplots sharing the x-axis
plt.xlabel("Time")

chebnodes = pset.cheb_t



axs[0, 0].plot(t_interp, q_fin[:, 0])
axs[0, 0].grid()
axs[0, 0].set_ylabel("q1")

axs[0, 1].plot(t_interp, q_fin[:, 1])
axs[0, 1].grid()
axs[0, 1].set_ylabel("q2")

axs[1, 0].plot(t_interp, qd_fin[:, 0])
axs[1, 0].grid()
axs[1, 0].set_ylabel("q1 dot")

axs[1, 1].plot(t_interp, qd_fin[:, 1])
axs[1, 1].grid()
axs[1, 1].set_ylabel("q2 dot")

for node in chebnodes:
    axs[0, 0].axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    axs[0, 1].axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    axs[1, 0].axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    axs[1, 1].axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)

plt.tight_layout()

plt.savefig("q_traj_penalty_new.png")