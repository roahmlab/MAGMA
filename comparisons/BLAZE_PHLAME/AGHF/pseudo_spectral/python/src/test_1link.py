"""
    Testing new experiment code.
"""

from experiment.experiment import Experiment
from experiment.models import ParameterSetBase
from experiment.models import ParamaterSetWorld
from experiment.models import ResultBase
from experiment.models import generate_parameter_sets

import ipdb
import numpy as np

NB = 5
# x0 = np.array([-np.pi/2, 0.0])[:, np.newaxis]
# xf = np.array([np.pi/2, 0.0])[:, np.newaxis]

FP_URDF = "../../../AGHF_comparisons/urdfs/pendulums/pen-5.urdf"
# FP_URDF = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/pendulums/pen-1.urdf"
x0 = np.zeros(shape=(2*NB, 1)).astype(dtype=np.double, order='F')
x0[0, 0] = -np.pi / 2
xf = np.zeros(shape=(2*NB, 1)).astype(dtype=np.double, order='F')
xf[0, 0] = np.pi / 2
FP_FOLDER = "/home/cesarramos/repos/AGHF/pseudo_spectral/python/temp_folder"
TIMEOUT = 120
RHS_EXTRA_ARGS = {'print_debug': False}
MAX_WORKERS = 25

# Generate parameter set
# param_set = ParameterSetBase(
#     name="1_link",
#     N=5,
#     s_max=10,
#     k=1e4,
#     abs_tol=1e-4,
#     rel_tol=1e-4,
#     method_name="cvode",
#     max_steps=1e8,
#     ns_points=int(1e3),
#     NB=NB,
#     j_type=(3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F'),
#     fp_urdf=FP_URDF,
#     x0=x0,
#     xf=xf,
# )
# param_set.update_for_line()

# Generate parameter sets
N_v = [5, 6]
s_max_v = [1e-4, 1e-3, 1e-2, 1e-1, 1]
k_v = [1e2, 1e3 ,1e5]
abs_tol_v = [1e-4]
rel_tol_v = [1e-4]
method_name = 'cvode'
run_name = '4link_grid_search'
max_steps = 1e8
ns_points = int(1e3)
j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
fp_urdf = FP_URDF


parameter_sets = generate_parameter_sets(
    N_v, s_max_v, k_v, abs_tol_v, rel_tol_v, run_name, method_name, max_steps,
                            ns_points, NB, j_type, fp_urdf, x0, xf)

print("Number of parameter sets: ", len(parameter_sets))
exp_pend = Experiment(parameter_sets=parameter_sets, folder_store=FP_FOLDER, timeout=TIMEOUT,
                      rhs_extra_args=RHS_EXTRA_ARGS)
exp_pend.run_parallel(max_workers=MAX_WORKERS)
# exp_pend.run_sequential(num_trials=1)
# res = exp_pend.run_single(param_set, timeout=120)


# ipdb.set_trace()