"""
Here we test the spiral system.
"""

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder


def main():
    p = 8
    s_max = 1e-4
    k = 1e3
    abs_tol = 1e-10
    rel_tol = 1e-10
    method_name = "cvode"
    max_steps = 1e8
    name = "test"
    ns_points = int(1e2)

    # p = 4
    # s_max = 100
    # k = 1e3
    # abs_tol = 1e-10
    # rel_tol = 1e-10
    # method_name = "cvode"
    # max_steps = 1e8
    # name = "test"
    # ns_points = int(1e2)

    A = np.array([[-0.7, -2], [2, -0.7]])
    B = np.array([[0], [1]])

    N = 1
    j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
    fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
    X0 = np.array([10, 0.5]).reshape(-1, 1).astype(dtype=np.double, order='F')
    Xf = np.array([0, 0]).reshape(-1, 1).astype(dtype=np.double, order='F')
    timeout = 60
    print_debug = False
    set_obstacles = False
    folder_store = "temp_store"
    fp_folder_store = os.path.join(os.getcwd(), "tests", folder_store)
    cleanup_folder(fp_folder_store)
    single_pset = ParameterSetBase(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, 
                                method_name, max_steps, ns_points, j_type, fp_urdf)
    psets_single = [ single_pset ]
    experiment = Experiment(psets_single, timeout, print_debug, set_obstacles, fp_folder_store)
    # experiment.run_sequential(1, mode="spiral")

    # fn = os.listdir(fp_folder_store)[0]
    # fp_file = os.path.join(fp_folder_store, fn)
    result = experiment.run_single(single_pset, mode="spiral", use_jacobian=False)
    post_aghf = PostAghf(result, mode="spiral")
    ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
    ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
    dt = 1e-4

    q_ini, qd_ini, tau_ini, t_ini = post_aghf.compute_qdd(ps_values_ini, dt)
    q_fin, qd_fin, tau_fin, t_fin = post_aghf.compute_qdd(ps_values_fin, dt)

    sol = post_aghf.first_result.sol
    vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec, real_s_span = \
        post_aghf.compute_along_s_spiral(dt, sol, A, B)
    
    print_ini_fin = lambda x, name: print(f"{name} <> Ini: {x[0]}, Fin: {x[-1]}")
    # print_ini_fin(vel_dif_vec, 'vel_dif_norm')
    # print_ini_fin(accel_dif_vec, 'acc_dif_norm')
    print_ini_fin(norm_ps_values_ds_vec, 'norm_ps_values_ds')
    print_ini_fin(u_sq_vec, 'u_sq')

    idx_min_u_sq = np.argmin(u_sq_vec)
    idx_min_norm_ps_values_ds = np.argmin(norm_ps_values_ds_vec)
    print(f"Minimum u squared: {u_sq_vec[idx_min_u_sq]}, s_value: {post_aghf.s_span[idx_min_u_sq]}")
    print(f"Minimum norm_ps_values_ds: {norm_ps_values_ds_vec[idx_min_norm_ps_values_ds]}, s_value: {post_aghf.s_span[idx_min_norm_ps_values_ds]}")

    fig, axs = plt.subplots(2, 1, sharex=True)  # 5 subplots in a vertical layout sharing the x-axis

    # make the y axis logscale
    
    axs[0].plot(real_s_span, norm_ps_values_ds_vec)
    axs[0].set_yscale('log')
    axs[0].set_ylabel("Norm PS Values DS")

    axs[1].plot(real_s_span, u_sq_vec)
    axs[1].set_ylabel("U squared")
    axs[1].set_yscale('log')

    plt.xlabel("X Label")  # Common x-axis label
    plt.show()
    # ipdb.set_trace()

    # plt.figure()
    # plt.subplot(3, 1, 1)
    # plt.plot(t_fin, q_fin, label='x_fin')
    # plt.plot(t_fin, q_ini, label='x_ini')

    # plt.ylabel('x_fin')
    # plt.legend()
    # plt.subplot(3, 1, 2)
    # plt.plot(t_fin, qd_fin, label='xd_fin')
    # plt.plot(t_fin, qd_ini, label='xd_ini')
    # plt.ylabel('xd_fin')
    # plt.legend()
    # plt.subplot(3, 1, 3)
    # plt.plot(t_fin, tau_fin, label='u_fin')
    # plt.plot(t_fin, tau_ini, label='u_ini')
    # plt.ylabel('u_fin')
    # plt.xlabel('Time')
    # plt.legend()
    # # plt.title(f"Result number: {ii}")
    # plt.tight_layout()

    # plt.figure()
    # plt.plot(q_fin, qd_fin, label='spiral')

    # plt.show()

    # I want 

if __name__ == "__main__":
    main()