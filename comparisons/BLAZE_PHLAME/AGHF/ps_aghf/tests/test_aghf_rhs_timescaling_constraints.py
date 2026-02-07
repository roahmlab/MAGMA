# unit test for input constraints with timescaling

import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind

class TestAghfInputConstraintsRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data_aghf_dp = os.path.join(base_dir, "tests/matlab_files/data_aghf_double_pendulum_rhs_constraints_b.mat")
        self.data = loadmat(fp_data_aghf_dp)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        self.test_X = self.data["test_X"].astype(dtype=np.double, order='F')
        self.test_Xd = self.data["test_Xd"].astype(dtype=np.double, order='F')
        self.test_Xdd = self.data["test_Xdd"].astype(dtype=np.double, order='F')
        self.test_scaling = self.data["test_scaling"].astype(dtype=np.double, order='F')
        self.test_Umax = self.data["test_Umax"].astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"][0][0]
        self.test_k_cons = self.data["test_k_cons"][0][0]

        # For debug uses:
        # self.C_dot = self.data["C_dots"].astype(dtype=np.double, order='F')
        # self.C_dot_Scaled = self.data["C_dots_Scaled"].astype(dtype=np.double, order='F')
        self.dLconsdx = self.data["DLconsdx"].astype(dtype=np.double, order='F')
        self.dt_pLcons_pxd = self.data["Dt_pLcons_pxd"].astype(dtype=np.double, order='F')
        # self.b_lows_1 = self.data["b_lows_1"].astype(dtype=np.double, order='F')
        # self.b_lows_2 = self.data["b_lows_2"].astype(dtype=np.double, order='F')
        # self.b_ups_1 = self.data["b_ups_1"].astype(dtype=np.double, order='F')
        # self.b_ups_2 = self.data["b_ups_2"].astype(dtype=np.double, order='F')
        # self.dt_g_lows_1 = self.data["dt_g_lows_1"].astype(dtype=np.double, order='F')
        # self.dt_g_lows_2 = self.data["dt_g_lows_2"].astype(dtype=np.double, order='F')
        # self.dt_g_ups_1 = self.data["dt_g_ups_1"].astype(dtype=np.double, order='F')
        # self.dt_g_ups_2 = self.data["dt_g_ups_2"].astype(dtype=np.double, order='F')
        # self.p_g_up_1_pxd_vec = self.data["p_g_up_1_pxd_vec"].astype(dtype=np.double, order='F')
        # self.p_g_up_2_pxd_vec = self.data["p_g_up_2_pxd_vec"].astype(dtype=np.double, order='F')
        # self.p_g_low_1_pxd_vec = self.data["p_g_low_1_pxd_vec"].astype(dtype=np.double, order='F')
        # self.p_g_low_2_pxd_vec = self.data["p_g_low_2_pxd_vec"].astype(dtype=np.double, order='F')
        # self.du_dxd = self.data["du_dxd_vec"].astype(dtype=np.double, order='F')

        self.aghf_rhs = self.data["AGHF_RHS_res"].astype(dtype=np.double, order='F')
        
        # NOTE: generate faux D and D2
        # self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        # self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D = np.zeros(shape=(3, 3)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(3, 3)).astype(dtype=np.double, order='F')

        # NOTE: placeholder since we are not testing endpoint penalties
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')

    def test_input_constraints_rhs(self):
        print("####### Running test_aghf_input_constraints_RHS")
        curr_dXi_ds = np.zeros(shape=(1, 4))
        curr_d_penalty_dx = np.zeros(shape=(1, 4))
        curr_d_dt_d_penalty_dxd = np.zeros(shape=(1, 4))
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests))
        mat_d_penalty_dx = np.zeros(shape=(4, self.num_tests))
        mat_d_dt_d_penalty_dxd = np.zeros(shape=(4, self.num_tests))
        k = self.test_k
        k_cons = self.test_k_cons
        c_cons = 50
        u_max = self.test_Umax[:,0].reshape(-1, 1).astype(dtype=np.double, order='F')
        u_min = (-1) * u_max
        # print("u_max: ", u_max)
        # print("u_min: ", u_min)
        # breakpoint()
        for ii in range(self.num_tests):
            scaling = self.test_scaling[0, ii]
            print("scaling: ", scaling)
            # print("self.test_scaling: ", self.test_scaling)
            X = self.test_X[:, ii].reshape(1, -1)
            # print("X.shape: ", X.shape)
            # print("X: ", X)
            Xd = self.test_Xd[:, ii].reshape(1, -1)
            Xdd = self.test_Xdd[:, ii].reshape(1, -1)
            aghf_wrapper_no_cons = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, scaling_val=scaling, use_jacobian=False)
            aghf_wrapper_no_cons.compute_AGHF_RHS(X, Xd, Xdd, 1, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, curr_dXi_ds)


            aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, scaling_val=scaling, use_jacobian=False)
            aghf_wrapper.set_activated_input_limits(u_min, u_max, c_cons, k_cons)
            # aghf_wrapper.compute_AGHF_RHS(X, Xd, Xdd, 1, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, curr_dXi_ds)
            aghf_wrapper.compute_d_penalty_dx(X, Xd, Xdd, 1, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, curr_d_penalty_dx)
            aghf_wrapper.compute_d_dt_d_penalty_dxd(X, Xd, Xdd, 1, self.X0_dX0_ddX0, self.Xf_dXf_ddXf, curr_d_dt_d_penalty_dxd)
            mat_dXi_ds[:, ii] = curr_dXi_ds
            mat_d_penalty_dx[:, ii] = curr_d_penalty_dx
            mat_d_dt_d_penalty_dxd[:, ii] = curr_d_dt_d_penalty_dxd

        np.testing.assert_allclose(mat_dXi_ds, self.aghf_rhs)
        np.testing.assert_allclose(mat_d_penalty_dx, self.dLconsdx)
        # breakpoint()
        np.testing.assert_allclose(mat_d_dt_d_penalty_dxd, self.dt_pLcons_pxd)
        # breakpoint()
       


if __name__ == "__main__":
    unittest.main()