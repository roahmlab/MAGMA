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


class TestExperimentPendulumSequentialSingle(unittest.TestCase):
    def setUp(self):
        # Parameter for ParameterSetBase
        p = 7 # Number of Chebyshev nodes
        name = "test" # Name of the run
        s_max = 10 # Maximum value of s
        k = 1e3 # Penalty parameter
        abs_tol = 1e-10
        rel_tol = 1e-10
        method_name = "cvode"
        max_steps = 1e2
        ns_points = int(1e2)
        # All the following lines are coupled
        N = 2 # Number of links
        j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
        fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
        X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
        X0[0] = -np.pi/2
        Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
        Xf[0] = np.pi/2

        # Parameters for Experiment
        timeout = 60
        print_debug = False
        folder_store = "temp_store"
        self.fp_folder_store = os.path.join(os.getcwd(), "tests", folder_store)
        # create folder if it does not exist
        cleanup_folder(self.fp_folder_store)

        self.psets_single = [ ParameterSetBase(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, 
                                               method_name, max_steps, ns_points, j_type, fp_urdf) ]
        self.experiment = Experiment(self.psets_single, timeout, print_debug, 
                                     self.fp_folder_store)
        
    def test_run_sequential(self):
        """
        TEST: 
            make sure that ps_values and d_ps_values_dt match
            make sure each solution along s(each trajectory) satifies BCs
            think of a test for control extraction
        """

        # self.experiment.run_sequential(1)
        # fn = os.listdir(self.fp_folder_store)[0]
        # fp_file = os.path.join(self.fp_folder_store, fn)
        # post_aghf = PostAghf(fp_file)
        result = self.experiment.run_single(self.psets_single[0])
        post_aghf = PostAghf(result)

        ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
        ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
        dt = 1e-4
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t)
        q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t)
        u_ini = post_aghf.compute_u_sq(q_ini, qd_ini, qdd_ini, dt)
        u_fin = post_aghf.compute_u_sq(q_fin, qd_fin, qdd_fin, dt)
        sol = post_aghf.first_result.sol
        # import ipdb; ipdb.set_trace()
        action_functional_vec, vel_dif_vec, accel_dif_vec, \
            norm_ps_values_ds_vec, u_sq_vec, real_s_span, _, _, _, _ = \
            post_aghf.compute_along_s(dt, sol)
        # ipdb.set_trace()

        
        fig, axs = plt.subplots(5, 1, sharex=True)  # 5 subplots in a vertical layout sharing the x-axis

        axs[0].plot(real_s_span, action_functional_vec)
        axs[0].set_ylabel("Action Functional")

        axs[1].plot(real_s_span, vel_dif_vec)
        axs[1].set_ylabel("Vel Dif")

        axs[2].plot(real_s_span, accel_dif_vec)
        axs[2].set_ylabel("Accel Dif")

        axs[3].plot(real_s_span, norm_ps_values_ds_vec)
        axs[3].set_ylabel("Norm PS Values DS")

        axs[4].plot(real_s_span, u_sq_vec)
        axs[4].set_ylabel("U squared")

        plt.xlabel("X Label")  # Common x-axis label
        plt.show()
        # ipdb.set_trace()

# class TestExperimentPendulumParallel(unittest.TestCase):
#     def setUp(self):
#         # To generate the list of parameter sets
#         p_v = [5, 6, 7, 8, 9]
#         s_max_v = [1e-2, 1, 10]
#         k_v = [1e4, 1e5]
#         abs_tol_v = [1e-4]
#         rel_tol_v = [1e-4]
#         run_name = "test"
#         method_name = "cvode"
#         max_steps = 1e8
#         ns_points = int(1e2)
#         # Number of links
#         N = 4
#         j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
#         fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
#         X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
#         X0[0] = -np.pi/2
#         Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
#         Xf[0] = np.pi/2
#         # generate_parameter_sets
#         self.psets = generate_parameter_sets(p_v, s_max_v, k_v, abs_tol_v, rel_tol_v, run_name, method_name,
#                                         max_steps, ns_points, N, j_type, fp_urdf, X0, Xf)
#         folder_store = "temp_store"
#         self.fp_folder_store = os.path.join(os.getcwd(), "tests", folder_store)
#         # create folder if it does not exist
#         cleanup_folder(self.fp_folder_store)
#         self.timeout = 60

#     def test_run_parallel(self):
#         # curr_psets = [self.psets[0]]
#         experiment = Experiment(self.psets, self.timeout, False, False, self.fp_folder_store)
#         experiment.run_parallel(max_workers=24)

class TestExperimentWithObstacles(unittest.TestCase):
    def setUp(self):
        pass

if __name__ == "__main__":
    unittest.main()

"""
    run_single:
        TEST:
            make sure that ps_values and d_ps_values_dt match
            make sure each solution along s(each trajectory) satifies BCs
    run_sequential:
        TEST: idem as run_single and make sure that each result matches the ParameterSetBase
    run_parallel:
        TEST: idem as run sequential
    store_experiment:
        Make sure that the stored experiment is the same as the object before storing.
"""