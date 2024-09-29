from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.result import ResultBase
from ps_aghf.aghf import PostAghf
from ps_aghf.control_extraction import compute_u_matrix_static

import os
import ipdb
import numpy as np
import pinocchio as pin
# fp = os.path.join(os.getcwd(), "storage/1_5_pend_BIG_csv/result_1_5_pend_big_all.pkl")
# df = load_from_pickle(fp)
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=6-s_max=100-k=100000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=18.413261890411377-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=5-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=48.08783555030823-fn_urdf=pen-5.urdf.pkl"

# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=10000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=7.79136848449707-fn_urdf=pen-5.urdf.pkl"

# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"


fp_base = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/5pend_high_smax/"
fn_str = "name=grid-search-pendulum-5-LINK-p=19-s_max=100-k=1000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=176.92112588882446-fn_urdf=pen-5.urdf.pkl"
fp_str = os.path.join(fp_base, fn_str)

dt = 1e-2

result = load_from_pickle(fp_str)
sol = result.sol
post_aghf = PostAghf(result)

t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )
q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(sol[0, :], t_interp)
model = pin.buildModelFromUrdf(post_aghf.fp_urdf)
tau = compute_u_matrix_static(q_ini, qd_ini, qdd_ini, model)
norm_u_real = np.sum(tau * tau, axis=1)
u_sq = dt * np.sum(norm_u_real)
print(u_sq)


# action_functional_vec_1, vel_dif_vec_1, accel_dif_vec_1, norm_dps_values_ds_vec_1, \
            #    u_sq_vec_1, real_s_span_1, Q_mat_1, Qd_mat_1, Qdd_mat_1, U_mat_1 = post_aghf.compute_along_s(dt, sol)

ipdb.set_trace()
# s_max_plot  = 1e-4
# plot_along_s_span(df, fp_str, s_max_plot)

# s_val = 1e-4
# # ipdb.set_trace()
# print_results(df, fp_str, s_val)
