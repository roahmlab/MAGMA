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
s_max = 100
k = 100
p  = 10
abs_tol = 1e-4
rel_tol = 1e-4
timeout = 200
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

ipdb.set_trace()