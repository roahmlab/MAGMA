import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind

class TestAghfInputConstraintsEndpointRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data_aghf_dp = os.path.join(base_dir, "tests/matlab_files/data_aghf_input_limits_endpoint_penalty.mat")
        self.data = loadmat(fp_data_aghf_dp)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        self.test_X = self.data["test_X"].astype(dtype=np.double, order='F')
        self.test_Xd = self.data["test_Xd"].astype(dtype=np.double, order='F')
        self.test_Xdd = self.data["test_Xdd"].astype(dtype=np.double, order='F')
        self.test_Umax = self.data["test_Umax"].astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"][0][0]
        self.test_k_cons = self.data["test_k_cons"][0][0]

        self.test_X = np.flipud(self.test_X)
        self.test_Xd = np.flipud(self.test_Xd)
        self.test_Xdd = np.flipud(self.test_Xdd)

        self.aghf_rhs = self.data["AGHF_RHS_res"].astype(dtype=np.double, order='F')

        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        
        self.test_X_e = self.test_X[1 : -1, :].astype(dtype=np.double, order='F')
        self.test_Xd_e = self.test_Xd[1 : -1, :].astype(dtype=np.double, order='F')
        self.test_Xdd_e = self.test_Xdd[1 : -1, :].astype(dtype=np.double, order='F')

        self.X0_dX0_ddX0 = np.hstack((self.test_X[0,:].reshape(self.N * 2, 1), self.test_Xd[0,:].reshape(self.N * 2, 1), self.test_Xdd[0,:].reshape(self.N * 2, 1))).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.hstack((self.test_X[-1,:].reshape(self.N * 2, 1), self.test_Xd[-1,:].reshape(self.N * 2, 1), self.test_Xdd[-1,:].reshape(self.N * 2, 1))).astype(dtype=np.double, order='F')


    def test_input_constraints_rhs(self):
        print("####### Running test_aghf_input_constraints_endpoint_RHS")
        mat_dXi_ds = np.zeros(shape=(self.num_tests, 4)).astype(dtype=np.double, order='F')

        X = self.test_X_e
        Xd = self.test_Xd_e
        Xdd = self.test_Xdd_e

        k = self.test_k
        k_cons = self.test_k_cons
        c_cons = 50

        u_max = self.test_Umax[0,:].reshape(-1, 1).astype(dtype=np.double, order='F')
        u_min = (-1) * u_max

        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, 1, False)
        aghf_wrapper.set_activated_input_limits_endpoint(u_min, u_max, c_cons, k_cons)
        aghf_wrapper.compute_AGHF_RHS(X, Xd, Xdd, self.num_tests, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, mat_dXi_ds)
        
        np.testing.assert_allclose(mat_dXi_ds, self.aghf_rhs)
if __name__ == "__main__":
    unittest.main()
