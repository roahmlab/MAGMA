import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.parameter_set import ParameterSetState
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder

class TestDoubleIntegratorVelCons(unittest.TestCase):
    def setUp(self):
        pass

    def test_single(self):
        # p = 10
        # s_max = 10
        # k = 1e3
        # mode = "doubleint"

        p = 10
        s_max = 80
        k = 1e4
        mode = "doubleint_vel_cons"


        abs_tol = 1e-4
        rel_tol = 1e-4
        method_name = "cvode"
        max_steps = 1e8
        ns_points = int(1e2)
        name = "test"
        N = 1
        j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
        fp_urdf = os.path.join(os.getcwd(), 
                               f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
        X0 = np.array([5, 5]).reshape(-1, 1).astype(dtype=np.double, order='F')
        Xf = np.array([0, 5]).reshape(-1, 1).astype(dtype=np.double, order='F')
        timeout = 60
        print_debug = False
        set_obstacles = False
        folder_store = "temp_store"
        self.fp_folder_store = os.path.join(os.getcwd(), "tests", folder_store)
        cleanup_folder(self.fp_folder_store)
        single_pset = ParameterSetBase(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, 
                            method_name, max_steps, ns_points, j_type, fp_urdf)
        # overriding straight line initial condition
        # single_pset.init_ps_values = single_pset.generate_ps_traj_min_accel_v2()

        # ipdb.set_trace()

        # run single experiment
        result = Experiment.run_single_static(pset=single_pset, timeout=timeout, mode=mode,
                                              print_debug=print_debug)
        post_aghf = PostAghf(result)

        # run post-processing
        ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
        ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
        dt = 1e-4
        # we need to compute the u sq by extracting the acceleration
        q_ini, qd_ini, tau_ini, t_ini = post_aghf.compute_qdd(ps_values_ini, dt)
        q_fin, qd_fin, tau_fin, t_fin = post_aghf.compute_qdd(ps_values_fin, dt)
        get_tau_sq = lambda tau, dt: dt * np.sum( np.sum(tau * tau, axis=1) )
        tau_sq_ini = get_tau_sq(tau_ini, dt)
        tau_sq_fin = get_tau_sq(tau_fin, dt)

        sol = post_aghf.first_result.sol
        # vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec = \
        #     post_aghf.compute_along_s_doubleint(dt, sol)
        _, vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec, _, _, _, _, _ = \
            post_aghf.compute_along_s(dt, sol)
        
        print("#" * 80)
        print_ini_fin = lambda x, name: print(f"{name} <> Ini: {x[0]}, Fin: {x[-1]}")
        print_ini_fin(vel_dif_vec, 'vel_dif_norm')
        print_ini_fin(accel_dif_vec, 'acc_dif_norm')
        print_ini_fin(norm_ps_values_ds_vec, 'norm_ps_values_ds')
        print_ini_fin(u_sq_vec, 'u_sq')

        idx_min_u_sq = np.argmin(u_sq_vec)
        idx_min_norm_ps_values_ds = np.argmin(norm_ps_values_ds_vec)
        print(f"Minimum u squared: {u_sq_vec[idx_min_u_sq]}, s_value: {post_aghf.s_span[idx_min_u_sq]}")
        print(f"Minimum norm_ps_values_ds: {norm_ps_values_ds_vec[idx_min_norm_ps_values_ds]}, s_value: {post_aghf.s_span[idx_min_norm_ps_values_ds]}")        

        print(f"Maximum value in velocity: {np.max(qd_fin)}")
        print(f"Minimum value in velocity: {np.min(qd_fin)}")

        plt.figure()
        plt.subplot(3, 1, 1)
        plt.plot(t_fin, q_fin, label='x_fin')
        # plt.plot(t_fin, q_ini, label='x_ini')
        plt.ylabel('x_fin')

        plt.legend()
        plt.subplot(3, 1, 2)
        plt.plot(t_fin, qd_fin, label='xd_fin')
        # plt.plot(t_fin, qd_ini, label='xd_ini')
        plt.ylabel('xd_fin')

        plt.legend()
        plt.subplot(3, 1, 3)
        plt.plot(t_fin, tau_fin, label='u_fin')
        # plt.plot(t_fin, tau_ini, label='u_ini')
        plt.ylabel('u_fin')
        plt.xlabel('Time')
        plt.legend()
        # plt.title(f"Result number: {ii}")

        # title for all the subplots

        plt.suptitle("Double integrator in mode: " + mode)  
        plt.tight_layout()
        plt.show()

if __name__ == '__main__':
    unittest.main()