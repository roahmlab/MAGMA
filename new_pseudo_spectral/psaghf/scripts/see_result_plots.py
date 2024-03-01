from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.result import ResultBase
from ps_aghf.aghf import PostAghf

import os
import ipdb

# fp = os.path.join(os.getcwd(), "storage/5_pend_LARGEST_search_space_csv/result_5_largest_search_space_all.pkl")
fp = os.path.join(os.getcwd(), "storage/5_pend_LARGEST_search_space_lowacc_csv/result_5_largest_search_space_all_lowacc.pkl")
df = load_from_pickle(fp)
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=6-s_max=100-k=100000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=18.413261890411377-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=5-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=48.08783555030823-fn_urdf=pen-5.urdf.pkl"

# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=100.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=3.390838623046875-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=4-s_max=100-k=10000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=5-t_solve=7.79136848449707-fn_urdf=pen-5.urdf.pkl"

# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/5pend_high_smax/name=grid-search-pendulum-5-LINK-p=29-s_max=100-k=1000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=220.92026448249817-fn_urdf=pen-5.urdf.pkl"
# fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/5pend_largest_search_space/name=grid-search-pendulum-5-LINK-p=17-s_max=100-k=1000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=169.86840891838074-fn_urdf=pen-5.urdf.pkl"

fp_str = "/home/enninful/Desktop/Mich_PhD/AGHF/new_pseudo_spectral/psaghf/storage/5pend_largest_search_space/name=grid-search-pendulum-5-LINK-lowacc-p=5-s_max=100-k=100.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=6.283141613006592-fn_urdf=pen-5.urdf.pkl"

s_max_plot  = 100
plot_along_s_span(df, fp_str, s_max_plot)

s_val = 0.215443469003189

# ipdb.set_trace()
print_results(df, fp_str, s_val)

