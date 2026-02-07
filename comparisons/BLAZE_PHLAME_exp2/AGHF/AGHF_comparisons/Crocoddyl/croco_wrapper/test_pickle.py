import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")

import ipdb
from ps_aghf.cheb import Cheb
from ps_aghf.utils import load_from_pickle

fn = "1_5_cone_hlp_swing/ps-aghf_n-links=3-ic_type=low_acc-dt=0.0001-idx=4-p=15-weight_xf=1000.pkl"

data = load_from_pickle(fn)

ipdb.set_trace()
