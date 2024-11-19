import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

"""
NOTE: To my future self about where are the matlab scripts that generated the mat files.
    They are in the matlab folder.
    : generate_values_for_testing_RHS_symb.m
"""
class TestAghfDoublePendulum(unittest.TestCase):
    # def setUp(self):
    #     fp_data_aghf_dp = os.path.join(os.getcwd(), "tests/matlab_files/data_aghf_double_pendulum.mat")
    #     self.data = loadmat(fp_data_aghf_dp)
    #     self.fp_urdf = os.path.abspath("../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
    #     self.N = 2
    #     self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
    #     self.num_tests = int(self.data['num_tests'][0][0])
    #     self.test_X = self.data['test_X']
    #     self.test_Xd = self.data['test_Xd']
    #     self.test_Xdd = self.data['test_Xdd']
    #     self.test_k = self.data['test_k'].reshape(-1)
    #     self.rhs_res = self.data['rhs_res']
    #     self.num_tests_barr = int(self.data['num_tests_barr'][0][0])
    #     self.test_X_barr = self.data['test_X_barr']
    #     self.test_Xd_barr = self.data['test_Xd_barr']
    #     self.test_Xdd_barr = self.data['test_Xdd_barr']
    #     self.test_k_barr = self.data['test_k_barr'].reshape(-1)
    #     self.single_obs_mat = self.data['single_obs_mat']
    #     self.tau = self.data['tau'][0][0]
    #     self.rhs_res_barr = self.data['rhs_res_barr']

    # def test_update_AGHF_no_obstacles(self):
    #     curr_dXi_ds = np.zeros(shape=(1, 4))
    #     mat_dXi_ds = np.zeros(shape=(4, self.num_tests))
    #     for ii in range(self.num_tests):
    #         k = self.test_k[ii]
    #         X = self.test_X[:, ii].reshape(1, -1)
    #         Xd = self.test_Xd[:, ii].reshape(1, -1)
    #         Xdd = self.test_Xdd[:, ii].reshape(1, -1)
    #         aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type)
    #         # ipdb.set_trace()
    #         aghf_wrapper.compute_AGHF_RHS(X, Xd, Xdd, 1, curr_dXi_ds)
    #         mat_dXi_ds[:, ii] = curr_dXi_ds
    #     np.testing.assert_allclose(mat_dXi_ds, self.rhs_res)

    def setUp(self):
        fp_data_aghf_dp = os.path.join(os.getcwd(), "matlab_files/data_aghf_double_pendulum_timescaling.mat") #generate by ps_aghf/matlabgen_RHS_double_pendulum_TimeScaling.m
        self.data = loadmat(fp_data_aghf_dp)
        self.fp_urdf = os.path.abspath("../../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.num_tests = int(self.data['num_tests'][0][0])
        self.test_X = self.data['test_X']
        self.test_Xd = self.data['test_Xd']
        self.test_Xdd = self.data['test_Xdd']
        self.test_k = self.data['test_k'].reshape(-1)
        self.test_a = self.data['test_a'].reshape(-1)
        self.rhs_res = self.data['rhs_res']

    def test_update_AGHF_no_obstacles(self):
        curr_dXi_ds = np.zeros(shape=(1, 4))
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests))
        for ii in range(self.num_tests):
            # print(f"Test {ii}")
            k = self.test_k[ii]
            scaling = self.test_a[ii]
            # print(scaling)
            X = self.test_X[:, ii].reshape(1, -1)
            Xd = self.test_Xd[:, ii].reshape(1, -1)
            Xdd = self.test_Xdd[:, ii].reshape(1, -1)
            aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, scaling)
            # aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type)
            # ipdb.set_trace()
            aghf_wrapper.compute_AGHF_RHS(X, Xd, Xdd, 1, scaling, curr_dXi_ds)
            mat_dXi_ds[:, ii] = curr_dXi_ds
        np.testing.assert_allclose(mat_dXi_ds, self.rhs_res)
    
    def test_update_AGHF_with_obstacle(self):
        pass
        """
        TODO: Update the test to work with the new formulation of the Lagrangian.
        """
        # curr_dXi_ds = np.zeros(shape=(1, 4))
        # mat_dXi_ds = np.zeros(shape=(4, self.num_tests_barr))
        # for ii in range(self.num_tests_barr):
        #     k = self.test_k_barr[ii]
        #     X = self.test_X_barr[:, ii].reshape(1, -1)
        #     Xd = self.test_Xd_barr[:, ii].reshape(1, -1)
        #     Xdd = self.test_Xdd_barr[:, ii].reshape(1, -1)
        #     aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type)
        #     obstacles = self.single_obs_mat[:, ii].reshape(1, -1)
        #     aghf_wrapper.set_obstacles(obstacles, self.tau)
        #     aghf_wrapper.update_AGHF(X, Xd, Xdd, 1, curr_dXi_ds)
        #     mat_dXi_ds[:, ii] = curr_dXi_ds

        # np.testing.assert_allclose(mat_dXi_ds, self.rhs_res_barr, rtol=1e-10)

    """
    Write a test to make sure that Xi and dXi match. Remember that modifying the BCs will 
        make it so that the accelerations will not match.
    """
        

# class TestAghfKinova(unittest.TestCase):
#     def setUp(self):
#         pass

# class TestAghfKinovaWithBarrier(unittest.TestCase):
#     def setUp(self):
#         pass

if __name__ == "__main__":
    unittest.main()

"""
fp_store = "../psaghf/tests/matlab_files/data_aghf_double_pendulum.mat";
save(fp_store, "num_tests", "test_X", "test_Xd", "test_Xdd", "test_k", "rhs_res", "num_tests_barr", ...
    "test_X_barr", "test_Xd_barr", "test_Xdd_barr", "test_k_barr", "tau", "rhs_res_barr", "single_obs_mat");


Will run the following for Double Pendulum and Kinova with and without Obstacles
    update_L: Updates L_store with the value of the lagrangian.
        TEST: Compare with the matlab implementation that uses pinocchio
        TEST: Compare with the matlab implementation that uses symbolic expressions

    integrand_action_functional: Computes the lagrangian for any t
        TEST:  Compare with the matlab implementation that uses pinocchio

    rhs_pde: 
        TEST: Compare with the matlab implementation that uses pinocchio
        TEST: Compare with the matlab implementation that uses symbolic expressions    
"""