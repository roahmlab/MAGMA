import unittest
from cheb import Cheb

class TestCheb(unittest.TestCase):
    def setUp(self, p, N, X0, Xf):
        self.cheb = Cheb(p, N, X0, Xf)

    """
        Given p, N, X0, Xf
            _compute_cheb_t: generate cheb_t in matlab
            _compute_D : idem
            get_cheb_coeffs: idem
            get_q_func_q_mat: idem for q_mat
            (encode, decode) encode -> decode and should get back the input
            get_joints_trajectory: make sure that the ps_values are part of the trajectory at times
            generate_ps_traj_line: make sure that can construct a line that matches X0, Xf
            generate_ps_traj_from_q_traj: make sure the interpolated trajectory matches the real one
                at the correct points
    """
    
