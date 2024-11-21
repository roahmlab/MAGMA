# unit test for input constraints

import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

class TestAghfActivatedInputConstraints(unittest.TestCase):
    def set_up(self):
        fp_data_aghf_dp = os.path.join(os.getcwd(), "matlab_files/data_aghf_input_constraints.mat")
        self.data = loadmat(fp_data_aghf_dp)
        self.fp_urdf = os.path.abspath("../../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(sefl.data["num_tests"][0][0])
        self.test_X = self.data["test_X"].astype(dtype=np.double, order='F')
        self.test_Xd = self.data["test_Xd"].astype(dtype=np.double, order='F')
        self.test_Xdd = self.data["test_Xdd"].astype(dtype=np.double, order='F')
        self.test_Umax = self.data["test_Umax"].astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"].astype(dtype=np.double, order='F')
        self.test_k_cons = self.data["test_k_cons"].astype(dtype=np.double, order='F')

        self.aghf_rhs = self.data["AGHF_RHS_res"].astype(dtype=np.double, order='F')

    def test_aghf_input_constraints_rhs(self):
        

