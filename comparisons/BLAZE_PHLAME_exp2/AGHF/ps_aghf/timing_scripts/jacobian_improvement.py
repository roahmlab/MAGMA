"""
The goal of this script is to time the AGHF solution time with and without jacobian.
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

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os


def single_timing(name, fp_urdf, s_max, k, p, abs_tol, rel_tol, timeout, N, X0, Xf, max_steps, ns_points, method_name, use_jacobian):
    j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
    pset = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=name, s_max=s_max, k=k, abs_tol=abs_tol, 
                            rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                            j_type=j_type, fp_urdf=fp_urdf)
    result = Experiment.run_single_static(pset=pset, timeout=timeout, use_jacobian=use_jacobian, print_debug=False)
    return result.t_solve

def run_batch_timing(name, fp_urdf, s_max, k, p, abs_tol, rel_tol, timeout, N, X0, Xf, max_steps, ns_points, method_name, n_runs):

    t_jacobian = []
    t_no_jacobian = []

    print("Run for: ", name, "WITHOUT Jacobian")
    for ii in range(n_runs):
        t_solve = single_timing(name, fp_urdf, s_max, k, p, abs_tol, rel_tol, timeout, N, X0, Xf, max_steps, ns_points, method_name, use_jacobian=False)
        print(f"{ii}: \t {t_solve}")
        t_no_jacobian.append(t_solve)

    print("Run for: ", name, "with Jacobian")
    for ii in range(n_runs):
        t_solve = single_timing(name, fp_urdf, s_max, k, p, abs_tol, rel_tol, timeout, N, X0, Xf, max_steps, ns_points, method_name, use_jacobian=True)
        print(f"{ii}: \t {t_solve}")
        t_jacobian.append(t_solve)
    
    print("Mean values: ")
    mean_t_jacobian = np.mean(t_jacobian)
    mean_t_no_jacobian = np.mean(t_no_jacobian)
    print("Mean time WITH JACOBIAN: ", mean_t_jacobian)
    print("Mean time WITHOUT JACOBIAN: ", mean_t_no_jacobian)
    print("Improvement: ", mean_t_no_jacobian / mean_t_jacobian)

    

# Common parameters
s_max = 1
k = 1e5
p  = 15
abs_tol = 1e-4
rel_tol = 1e-4
n_runs = 10
timeout = 200
method_name = "cvode"
max_steps = 1e8
ns_points = 50

print("#" * 55)

# Params for the kinova
fp_urdf_ki = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
N_ki = 7
name_ki = "kinova-arm"
# X0_ki = np.zeros(shape=(2*N_ki, 1), dtype=np.double, order='F')
# X0_ki[0 : N_ki, 0] = -np.pi / 2
# Xf_ki = np.zeros(shape=(2*N_ki, 1), dtype=np.double, order='F')
# Xf_ki[0 : N_ki, 0] = np.pi / 2

X0_ki = np.array([-1.0, -1.0, -1.0, -1.0,-1.0, -1.0, -1.0,  -2.48810803, 
  0.17484752,   5.44867024, -10.67093101, 3.74048155,  -1.46462768,
  2.42287559]).reshape((-1, 1), order='F')
Xf_ki = np.array([-4.66060394, -2.40998571,  6.21577519,  1.68012623, 
  5.866344  , -2.22999715, -0.14888382, -3.10241871, -0.8535074 ,
  -6.6003043 , -1.06186214,  3.59863419, -3.54590153,  3.28717275]).reshape((-1, 1), order='F')

run_batch_timing(name=name_ki, fp_urdf=fp_urdf_ki, s_max=s_max, k=k, p=p, abs_tol=abs_tol, rel_tol=rel_tol, timeout=timeout, 
                 N=N_ki, X0=X0_ki, Xf=Xf_ki, max_steps=max_steps, ns_points=ns_points, method_name=method_name, n_runs=n_runs)

print("#" * 55)

# # Parameters for double pendulum
# N_2p = 2
# name_2p = "2-link-pendulum"
# fp_urdf_2p = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N_2p)}.urdf")
# X0_2p = np.zeros(shape=(2*N_2p, 1), dtype=np.double, order='F')
# X0_2p[0] = -np.pi/2
# Xf_2p = np.zeros(shape=(2*N_2p, 1), dtype=np.double, order='F')
# Xf_2p[0] = np.pi/2

# run_batch_timing(name=name_2p, fp_urdf=fp_urdf_2p, s_max=s_max, k=k, p=p, abs_tol=abs_tol, rel_tol=rel_tol, timeout=timeout, 
#                  N=N_2p, X0=X0_2p, Xf=Xf_2p, max_steps=max_steps, ns_points=ns_points, method_name=method_name, n_runs=n_runs)

# print("#" * 55)

# # Params for 5link pendulum
# N_5p = 5
# name_5p = "5-link-pendulum"
# fp_urdf_5p = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N_5p)}.urdf")
# X0_5p = np.zeros(shape=(2*N_5p, 1), dtype=np.double, order='F')
# X0_5p[0] = -np.pi/2
# Xf_5p = np.zeros(shape=(2*N_5p, 1), dtype=np.double, order='F')
# Xf_5p[0] = np.pi/2

# run_batch_timing(name=name_5p, fp_urdf=fp_urdf_5p, s_max=s_max, k=k, p=p, abs_tol=abs_tol, rel_tol=rel_tol, timeout=timeout, 
#                  N=N_5p, X0=X0_5p, Xf=Xf_5p, max_steps=max_steps, ns_points=ns_points, method_name=method_name, n_runs=n_runs)



