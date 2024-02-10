import unittest
import numpy as np

from ps_aghf.cheb import Cheb

class TestChebFunctions(unittest.TestCase):
    def setUp(self):
        p = 3
        N = 2
        X0 = np.zeros(shape=(2*N, 1)).astype(np.double, order='F')
        X0[0] = - np.pi / 2
        Xf = np.zeros(shape=(2*N, 1)).astype(np.double, order='F')
        Xf[0] = np.pi / 2
        self.cheb_ins = Cheb(p, N, X0, Xf)

    # def test_cheb_t_computation(self):
    #     # Test if the cheb_t vector is computed correctly
    #     cheb_t = self.cheb_instance._compute_cheb_t()
    #     expected_result = np.array([[ 1.00000000e+00],
    #                                 [ 5.00000000e-01],
    #                                 [ 6.12323400e-17],
    #                                 [-5.00000000e-01],
    #                                 [-1.00000000e+00]])
    #     np.testing.assert_array_almost_equal(cheb_t, expected_result)
        
"""
_compute_cheb_t: computes chebnodes(now called cheb_t)
    TEST: Compute cheb_t in matlab using cheb_helper_function and store it. Then compare with the 
          result in python.
_compute_D: computes the differentiation matrix
    TEST: idem as _compute_cheb_t

_compute_q_func: computes q_func(a function). This function returns a vector of p+1 elements. Entry j-th
    represents the j-th degree polynomial value. The argument of the function is time(scalar).
    TEST: Call the equivalent function in matlab and compare the result with python.

_get_q_mat:
    Each row represent time. Each column represent a different degree of the polynomial
    TEST: idem as _compute_D

_get_cheb_coeffs: Given pseudo-spectral values computes the corresponding chebyshev coefficients.
    TEST: idem as -compute_D, comparing with chebinterp(from matlab).

encode, decode: try encoding and decoding and making sure we obtain the same input.

get_joints_trajectory: Generates a trajectory from ps_values and t
    TEST: make sure that the ps_values are part of the trajectory at times

generate_ps_traj_line: Generates a initial trajectory that is a line connecting Xf and X0.
    TEST: make sure that the ps_values are part of the trajectory at times

generate_ps_traj_from_q_traj: 
    TEST: make sure that the ps_values are part of the trajectory at times
"""