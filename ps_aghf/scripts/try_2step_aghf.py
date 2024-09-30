"""
First solve to align the velocities and accelerations(i.e, large k)
Then solve to minimize u^2 (i.e, k = 1) or so
"""
from ps_aghf.aghf import PostAghf
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.plotting import plot_along_s_span_from_vecs

import ipdb
import numpy as np
import os


# Parameters for both runs
dt = 1e-3
p = 6
N = 5
abs_tol = 1e-4
rel_tol = 1e-4
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi/2
Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi/2
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e1)
timeout = 10
# Parameters for the first run
k_1 = 1e7
s_max_1 = 10
name_1 = "first_run"
# parameters for the second run
k_2 = 1e3
s_max_2 = 0.02
name_2 = "second_run"
# parameters for the third run
k_3 = 1e6
s_max_3 = 5
name_3 = "third_run"


pset_1 = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=name_1, s_max=s_max_1, k=k_1, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf)

result_1 = Experiment.run_single_static(pset=pset_1, timeout=timeout)
print(f"Finished first run in: {result_1.t_solve} seconds.")
sol = result_1.sol
post_aghf = PostAghf(result_1)
action_functional_vec_1, vel_dif_vec_1, accel_dif_vec_1, norm_dps_values_ds_vec_1, \
               u_sq_vec_1, real_s_span_1, Q_mat_1, Qd_mat_1, Qdd_mat_1, U_mat_1 = post_aghf.compute_along_s(dt, sol)
print("vel dif ini: ", vel_dif_vec_1[0])
print("vel dif fin: ",vel_dif_vec_1[-1])
print("accel dif ini: ", accel_dif_vec_1[0])
print("accel dif fin: ", accel_dif_vec_1[-1])
print("action functional ini: ", action_functional_vec_1[0])
print("action functional fin: ", action_functional_vec_1[-1])
print("norm dps values ds ini: ", norm_dps_values_ds_vec_1[0])
print("norm dps values ds fin: ", norm_dps_values_ds_vec_1[-1])
print("u_sq ini: ", u_sq_vec_1[0])
print("u_sq fin: ", u_sq_vec_1[-1])


pset_2 = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=name_2, s_max=s_max_2, k=k_2, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf)
# Overrride the initial condition with the final condition of the first run
pset_2.init_ps_values = sol[-1, :].reshape(-1, 1)
result_2 = Experiment.run_single_static(pset=pset_2, timeout=timeout)
print(f"Finished second run in: {result_2.t_solve} seconds.")
sol_2 = result_2.sol
post_aghf_2 = PostAghf(result_2)
action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
               u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf_2.compute_along_s(dt, sol_2)
print("vel dif ini: ", vel_dif_vec[0])
print("vel dif fin: ",vel_dif_vec[-1])
print("accel dif ini: ", accel_dif_vec[0])
print("accel dif fin: ", accel_dif_vec[-1])
print("action functional ini: ", action_functional_vec[0])
print("action functional fin: ", action_functional_vec[-1])
print("norm dps values ds ini: ", norm_dps_values_ds_vec[0])
print("norm dps values ds fin: ", norm_dps_values_ds_vec[-1])
print("u_sq ini: ", u_sq_vec[0])
print("u_sq fin: ", u_sq_vec[-1])

plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec,
                                norm_dps_values_ds_vec, u_sq_vec, real_s_span, Q_mat,
                                Qd_mat, Qdd_mat, U_mat, result_2, post_aghf)

# NOTE: 3rd run
pset_3 = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=name_3, s_max=s_max_3, k=k_3, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf)
pset_3.init_ps_values = sol_2[-1, :].reshape(-1, 1)
result_3 = Experiment.run_single_static(pset=pset_3, timeout=timeout)
print(f"Finished third run in: {result_3.t_solve} seconds.")
sol_3 = result_3.sol
post_aghf_3 = PostAghf(result_3)
action_functional_vec_3, vel_dif_vec_3, accel_dif_vec_3, norm_dps_values_ds_vec_3, \
               u_sq_vec_3, real_s_span_3, Q_mat_3, Qd_mat_3, Qdd_mat_3, U_mat_3 = post_aghf_3.compute_along_s(dt, sol_3)
print("vel dif ini: ", vel_dif_vec_3[0])
print("vel dif fin: ",vel_dif_vec_3[-1])
print("accel dif ini: ", accel_dif_vec_3[0])
print("accel dif fin: ", accel_dif_vec_3[-1])
print("action functional ini: ", action_functional_vec_3[0])
print("action functional fin: ", action_functional_vec_3[-1])
print("norm dps values ds ini: ", norm_dps_values_ds_vec_3[0])
print("norm dps values ds fin: ", norm_dps_values_ds_vec_3[-1])
print("u_sq ini: ", u_sq_vec_3[0])
print("u_sq fin: ", u_sq_vec_3[-1])


# ps_values_1 = sol[-1, :].reshape(-1, 1)
# ps_values_2 = sol_2[0, :].reshape(-1, 1)

# Xi_1 = post_aghf.encode(ps_values_1).astype(dtype=np.double, order='F')
# Xi_2 = post_aghf_2.encode(ps_values_2).astype(dtype=np.double, order='F')
# dXi_1 = (post_aghf.D @ Xi_1).astype(dtype=np.double, order='F')
# dXi_2 = (post_aghf_2.D @ Xi_2).astype(dtype=np.double, order='F')
# ddXi_1 = (post_aghf.D2 @ Xi_1).astype(dtype=np.double, order='F')
# ddXi_2 = (post_aghf_2.D2 @ Xi_2).astype(dtype=np.double, order='F')

# store_1 = np.zeros_like(Xi_1).astype(dtype=np.double, order='F')
# store_2 = np.zeros_like(Xi_1).astype(dtype=np.double, order='F')

# post_aghf.aghf_wrapper.update_NMT(Xi_1, dXi_1, ddXi_1, post_aghf.p + 1, store_1)
# post_aghf_2.aghf_wrapper.update_NMT(Xi_2, dXi_2, ddXi_2, post_aghf.p + 1, store_2)
# d_ps_values_ds = self.decode(self.dXi_ds)

# ipdb.set_trace()