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
    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data_aghf_dp = os.path.join(base_dir, "tests/matlab_files/data_aghf_double_pendulum_timescaling_one.mat")
        self.fp_urdf = os.path.join(base_dir, "../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.data = loadmat(fp_data_aghf_dp)
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.num_tests = int(self.data['num_tests'][0][0])
        self.test_X = self.data['test_X']
        self.test_Xd = self.data['test_Xd']
        self.test_Xdd = self.data['test_Xdd']
        self.test_k = self.data['test_k'].reshape(-1)
        self.test_a = self.data['test_a'].reshape(-1)
        self.rhs_res = self.data['rhs_res']

        # NOTE: kind of hacky, but D and D2 are slow to generate with many tests
        self.D = np.zeros(shape=(3, 3)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(3, 3)).astype(dtype=np.double, order='F')

        # NOTE: placeholder since we are not testing endpoint penalties
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')

    def test_update_AGHF_no_obstacles(self):
        curr_dXi_ds = np.zeros(shape=(1, 4))
        curr_dXi_ds_timescaling = np.zeros(shape=(1, 4))
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests))
        mat_dXi_ds_timescaling = np.zeros(shape=(4, self.num_tests))
        for ii in range(self.num_tests):
            # print(f"Test {ii}")
            k = self.test_k[ii]
            scaling = self.test_a[ii]
            # print(scaling)
            X = self.test_X[:, ii].reshape(1, -1)
            Xd = self.test_Xd[:, ii].reshape(1, -1)
            Xdd = self.test_Xdd[:, ii].reshape(1, -1)
            aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, scaling_val=scaling, use_jacobian=False)
            aghf_wrapper.compute_AGHF_RHS_no_timescaling(X, Xd, Xdd, 1, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, curr_dXi_ds)
            mat_dXi_ds[:, ii] = curr_dXi_ds
            aghf_wrapper.compute_AGHF_RHS(X, Xd, Xdd, 1, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, curr_dXi_ds_timescaling)
            mat_dXi_ds_timescaling[:, ii] = curr_dXi_ds_timescaling
        np.testing.assert_allclose(mat_dXi_ds, self.rhs_res)
        np.testing.assert_allclose(mat_dXi_ds_timescaling, self.rhs_res)
        np.testing.assert_allclose(mat_dXi_ds, mat_dXi_ds_timescaling)
        # ipdb.set_trace()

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