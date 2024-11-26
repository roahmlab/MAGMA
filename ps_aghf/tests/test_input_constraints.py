# unit test for input constraints

import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind

class TestAghfActivatedInputConstraints(unittest.TestCase):
    def setUp(self):
        fp_data_aghf_dp = os.path.join(os.getcwd(), "matlab_files/data_aghf_input_constraints.mat")
        self.data = loadmat(fp_data_aghf_dp)

        self.fp_urdf = os.path.abspath("../../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        self.test_X = self.data["test_X"].astype(dtype=np.double, order='F')
        self.test_Xd = self.data["test_Xd"].astype(dtype=np.double, order='F')
        self.test_Xdd = self.data["test_Xdd"].astype(dtype=np.double, order='F')
        self.test_Umax = self.data["test_Umax"].astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"].reshape(-1).astype(dtype=np.double, order='F')
        self.test_k_cons = self.data["test_k_cons"].reshape(-1).astype(dtype=np.double, order='F')

        self.aghf_rhs = self.data["AGHF_RHS_res"].astype(dtype=np.double, order='F')

    def test_aghf_input_constraints_rhs(self):
        curr_dXi_ds = np.zeros(shape=(4, 1))
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests))

        for ii in range(self.num_tests):
            k = self.test_k[ii]
            k_cons = self.test_k_cons[ii]
            c_cons = 50
            X = self.test_X[:,ii].reshape(-1, 1).astype(dtype=np.double, order='F')
            Xd = self.test_Xd[:,ii].reshape(-1, 1).astype(dtype=np.double, order='F')
            Xdd = self.test_Xdd[:,ii].reshape(-1, 1).astype(dtype=np.double, order='F')

            u_max = self.test_Umax[:,0].reshape(-1, 1).astype(dtype=np.double, order='F')
            u_min = (-1) * u_max

            aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type)
            aghf_wrapper.set_activated_input_limits(u_min, u_max, c_cons, k_cons)
            aghf_wrapper.update_NMT_aug(X, Xd, Xdd, curr_dXi_ds)
            mat_dXi_ds[:,ii] = np.squeeze(curr_dXi_ds)

        
        np.testing.assert_allclose(mat_dXi_ds, self.aghf_rhs)


if __name__ == "__main__":
    unittest.main()

        

