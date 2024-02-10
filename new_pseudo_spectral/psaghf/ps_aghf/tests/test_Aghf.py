import unittest
from cheb import Cheb
from aghf import Aghf
from parameter_set import ParameterSetBase

class TestAghf(unittest.TestCase):
    def setUp(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
              ns_points, j_type, fp_urdf, print_debug, log_fn, abs_tol_lagr, rel_tol_lagr):

        self.cheb = Cheb(p, N, X0, Xf)
        self.pset = ParameterSetBase(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, 
                                              method_name, max_steps, ns_points, j_type, fp_urdf)
        self.aghf = Aghf(self.pset, print_debug, log_fn, abs_tol_lagr, rel_tol_lagr)

        
    """
        update_L: Compare with mat file, make sure we get the same L
        integrand_action_functional: similar test to update_L, only that the inputs are (Xi, dXi)
            instead of (X, dX)
        rhs_pde: Compare cout with mat file
    """
    
