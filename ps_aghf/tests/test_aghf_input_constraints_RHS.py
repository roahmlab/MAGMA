# unit test for input constraints

import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind

class TestAghfInputConstraintsRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data_aghf_dp = os.path.join(base_dir, "tests/matlab_files/data_aghf_input_constraints_const_k.mat")
        self.data = loadmat(fp_data_aghf_dp)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        self.test_X = np.transpose(self.data["test_X"]).astype(dtype=np.double, order='F')
        self.test_Xd = np.transpose(self.data["test_Xd"]).astype(dtype=np.double, order='F')
        self.test_Xdd = np.transpose(self.data["test_Xdd"]).astype(dtype=np.double, order='F')
        self.test_Umax = self.data["test_Umax"].astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"][0][0]
        self.test_k_cons = self.data["test_k_cons"][0][0]

        self.aghf_rhs = np.transpose(self.data["AGHF_RHS_res"]).astype(dtype=np.double, order='F')
        
        # NOTE: kind of hacky, but D and D2 are slow to generate with 1000 tests
        self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')

        # NOTE: placeholder since we are not testing endpoint penalties
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')


    def test_input_constraints_rhs(self):
        print("####### Running test_aghf_input_constraints_RHS")
        mat_dXi_ds = np.zeros(shape=(self.num_tests, 4)).astype(dtype=np.double, order='F')

        X = self.test_X
        Xd = self.test_Xd
        Xdd = self.test_Xdd

        k = self.test_k
        k_cons = self.test_k_cons
        c_cons = 50

        u_max = self.test_Umax[:,0].reshape(-1, 1).astype(dtype=np.double, order='F')
        u_min = (-1) * u_max

        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, use_jacobian=False)
        aghf_wrapper.set_activated_input_limits(u_min, u_max, c_cons, k_cons)
        aghf_wrapper.compute_AGHF_RHS(X, Xd, Xdd, self.num_tests, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, mat_dXi_ds)
        
        np.testing.assert_allclose(mat_dXi_ds, self.aghf_rhs)


if __name__ == "__main__":
    unittest.main()

        

