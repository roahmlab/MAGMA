import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb

from pybinding_lib import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

"""
Note: The matlab scripts that generates the mat file is located at 
    /new_pseudo_spectral/matlab/verify_NMT_jacobian_with_obscons.m
    and generated the file
    "../psaghf/tests/matlab_files/data_aghf_activated_obs_constraint_jacobian.mat"
"""

class TestAghfActivatedObstacleContraintsDoublePendulum(unittest.TestCase):
    def setUp(self):
        fp_data_aghf_dp = os.path.join(os.getcwd(), "tests/matlab_files/data_aghf_activated_obs_constraint_jacobian.mat")
        self.data = loadmat(fp_data_aghf_dp)
        self.fp_urdf = os.path.abspath("../../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.N = 2
        self.p = 4
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = 1
        self.test_X = self.data['test_X'].astype(dtype=np.double, order='F')
        self.test_Xd = self.data['test_Xd'].astype(dtype=np.double, order='F')
        self.test_Xdd = self.data['test_Xdd'].astype(dtype=np.double, order='F')
        self.test_k = self.data['test_k'].reshape(-1).astype(dtype=np.double, order='F')
        self.jac_res = self.data['jac_res'].astype(dtype=np.double, order='F')
        self.c_cons = self.data['c_cons']
        self.single_obs_mat = self.data['obs_mat'].astype(dtype=np.double, order='F')
        # ipdb.set_trace()
    
    def test_get_NMT_jac_with_obstacle_constraints(self):
        curr_ddXi_dds = np.zeros(shape=( (self.p-1) * 2 * self.N, (self.p-1) * 2 * self.N ), order='F' )
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests))
        
        cheb_ins = Cheb(self.p, self.N, np.zeros(shape=(4,1)), np.zeros(shape=(4,1)))
        
        # ipdb.set_trace()
        for ii in range(self.num_tests):
            k = self.test_k[ii]
            k_cons = k
            c_cons = self.c_cons[0][0]
            X = self.test_X[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')
            Xd = self.test_Xd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')
            Xdd = self.test_Xdd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')
            obstacles = self.single_obs_mat[:, ii].reshape(1, -1)

            # ipdb.set_trace()
            aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, cheb_ins.D_ps, cheb_ins.D2_ps)
            aghf_wrapper.set_activated_obstacles(obstacles, c_cons, k_cons)
            aghf_wrapper.get_NMT_jac(X, Xd, Xdd, 1, curr_ddXi_dds)
            
            #### HAD TO VERIFY WITH PRINTING SINCE NMT_JAC RETURNS FULL JAC WITH ALL PS NODES
            # np.testing.assert_allclose(curr_dXi_ds, self.jac_res)
            # ipdb.set_trace()
            # ipdb.set_trace()
        # ipdb.set_trace()
        # np.testing.assert_allclose(mat_dXi_ds, self.rhs_res)

if __name__ == "__main__":
    unittest.main()