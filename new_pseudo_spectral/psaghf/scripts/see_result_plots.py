from ps_aghf.plotting import plot_along_s_span
from ps_aghf.utils import load_from_pickle

import os

fp = os.path.join(os.getcwd(), "storage/1_5_pend_BIG_csv/result_1_5_pend_big_all.pkl")
df = load_from_pickle(fp)
fp_str = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/1_5_pend_gs_BIG/name=grid-search-pendulums-p=8-s_max=100-k=1000000.0-abs_tol=1e-10-rel_tol=1e-10-method_name=cvode-N=4-t_solve=2.022737503051758-fn_urdf=pen-4.urdf.pkl"
plot_along_s_span(df, fp_str, 10)
