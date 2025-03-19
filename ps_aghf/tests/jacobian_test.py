import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind

class TestJacobian(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data_aghf_dp = os.path.join(base_dir, "tests/matlab_files/data_aghf_d_dxdd_AGHF_RHS.mat")
        self.data = loadmat(fp_data_aghf_dp)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.p = 7
        self.cheb_t = self._compute_cheb_t()
        self.D = self._compute_D()
        self.D2 = np.linalg.matrix_power(self.D, 2)
        self.D_ps = self.D[1 : -1, 1 : -1].astype(dtype=np.double, order='F')
        self.D2_ps = self.D2[1 : -1, 1 : -1].astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        self.test_X = np.transpose(self.data["test_X"]).astype(dtype=np.double, order='F')
        self.test_Xd = np.transpose(self.data["test_Xd"]).astype(dtype=np.double, order='F')
        self.test_Xdd = np.transpose(self.data["test_Xdd"]).astype(dtype=np.double, order='F')
        self.test_Umax = self.data["test_Umax"].astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"][0][0]
        self.test_k_cons = self.data["test_k_cons"][0][0]

        self.d_dxdd_AGHF_RHS = self.data["d_dxdd_AGHF_RHS_res"].astype(dtype=np.double, order='F')
       


    def test_input_constraints_rhs(self):
        print("####### Running test_aghf_input_constraints_RHS")

        k = self.test_k
        k_cons = self.test_k_cons
        c_cons = 50

        u_max = self.test_Umax[:,0].reshape(-1, 1).astype(dtype=np.double, order='F')
        u_min = (-1) * u_max

        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D_ps, self.D2_ps)
        aghf_wrapper.set_activated_input_limits(u_min, u_max, c_cons, k_cons)

        for i in range(477, self.num_tests):

            dHdot_dx_1 = np.zeros(shape=(4, 4)).astype(dtype=np.double, order='F')
            dHdot_dx_2 = np.zeros(shape=(4, 4)).astype(dtype=np.double, order='F')
            dHdot_dx_3 = np.zeros(shape=(4, 4)).astype(dtype=np.double, order='F')
            dHdot_dx_4 = np.zeros(shape=(4, 2)).astype(dtype=np.double, order='F')

            X = self.test_X[i,:].reshape(-1, 1).astype(dtype=np.double, order='F')
            Xd = self.test_Xd[i,:].reshape(-1, 1).astype(dtype=np.double, order='F')
            Xdd = self.test_Xdd[i,:].reshape(-1, 1).astype(dtype=np.double, order='F')
            
            aghf_wrapper.jacobian_test(X, Xd, Xdd, dHdot_dx_1, dHdot_dx_2, dHdot_dx_3, dHdot_dx_4)
            
            print(i)
            print(dHdot_dx_3)
            print(self.d_dxdd_AGHF_RHS[:,:,i])
            
            # need higher tolerance here for smaller numbers that are computed less accurately, but still 
            # captured within the double type since precision does not matter for double, only # of sig figs
            np.testing.assert_allclose(dHdot_dx_3, self.d_dxdd_AGHF_RHS[:,:,i],atol=2e-07)


   
    def _compute_cheb_t(self):
        """
        NOTE: The time vector is [1, ... , -1]
        Computes chebnodes
        Returns:
            - chebnodes (np.ndarray): (l,)
        """
        # return np.cos(np.pi * np.arange(self.p + 1) / self.p).reshape(-1, 1)
        return np.cos(np.pi * np.arange(self.p + 1) / self.p).reshape(-1)
    
    def _compute_D(self):
        """
        Computes the differentiation matrix
        Args:
            - cheb_t (np.ndarray): Times at which we will evaluate the value of the function.
            - p (int): Degree of the chebyshev polynomial
        Returns:
            - D (np.ndarray): (p+1, p+1)
        """

        D = np.zeros((self.p+1, self.p+1))
        c = np.ones(self.cheb_t.shape)
        c[0] = 2
        c[-1] = 2

        for i in range(self.p+1):
            for j in range(self.p+1):
                if (i == 0 and j == 0):
                    D[i,j] = (2 * self.p**2 + 1)/6
                elif( i == self.p and j == self.p):
                    D[i,j] = -(2 * self.p**2 + 1)/6
                elif(i==j):
                    D[i,j] = -self.cheb_t[i]/(2*(1 - self.cheb_t[i]**2)) 
                else:
                    D[i,j] = c[i]/c[j] * (-1)**(i+j)/(self.cheb_t[i] - self.cheb_t[j])
        return D

if __name__ == "__main__":
    unittest.main()

        

