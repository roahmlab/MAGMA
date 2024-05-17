"""
We want to test the RHS analytic(pinochcio) with the one obtained symbolically in matlab when using the activated obstacle formulation.

matlab script that generates the data: dp_shere_constraint_gen_rhs.m
matlab file:  psaghf/tests/matlab_files/data_double_pendulum_aug_aghf_sphere_constraints_rhs.mat
"""


import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest

from pybinding_lib import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf


class TestAghfDoublePendulumSphereConstraintSingleObstacle(unittest.TestCase):
    def setUp(self):
        fp_data_aghf_dp = os.path.join(os.getcwd(), "tests/matlab_files/data_double_pendulum_aug_aghf_sphere_constraints_rhs.mat")
        self.data = loadmat(fp_data_aghf_dp)
        self.fp_urdf = os.path.abspath("../../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.num_tests = int(self.data['num_tests'][0][0])
        self.test_X = self.data['test_X']
        self.test_Xd = self.data['test_Xd']
        self.test_Xdd = self.data['test_Xdd']
        self.test_k = self.data['test_k'].reshape(-1)
        self.test_k_cons = self.data['test_k_cons'].reshape(-1)
        self.test_c_cons = self.data['c_cons'].reshape(-1)
        self.rhs_res = self.data['rhs_res']
        self.single_obs_mat = self.data['single_obs_mat'].T
    
    def test_update_NMT_with_obstacles(self):
        curr_dXi_ds = np.zeros(shape=(1, 4))
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests))
        for ii in range(self.num_tests):
            k = self.test_k[ii]
            k_cons = self.test_k_cons[ii]
            c_cons = self.test_c_cons[ii]
            X = self.test_X[:, ii].reshape(1, -1)
            Xd = self.test_Xd[:, ii].reshape(1, -1)
            Xdd = self.test_Xdd[:, ii].reshape(1, -1)

            aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type)
            aghf_wrapper.set_activated_obstacles(self.single_obs_mat, c_cons, k_cons)
            aghf_wrapper.update_NMT_aug(X, Xd, Xdd, 1, curr_dXi_ds)
            mat_dXi_ds[:, ii] = curr_dXi_ds
            # ipdb.set_trace()
        np.testing.assert_allclose(mat_dXi_ds, self.rhs_res)

if __name__ == "__main__":
    unittest.main()