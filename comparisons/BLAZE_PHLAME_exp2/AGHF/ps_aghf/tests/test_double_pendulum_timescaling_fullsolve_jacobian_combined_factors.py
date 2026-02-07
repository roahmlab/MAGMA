"""
We solve the AGHF for the double pendulum with the timescaling version.
No barrier and no state constraints are concerned.
where g_i(x) is an inequality constraint, and S(g_i(x)) is the step function(or activation function).
We use the parameters from matlab produced by the script "dp_state_constraints_gen_param.m" when the 
timescaling factor is specified as [0.01, 0.05, 0.1, 0.5, 1, 5, 10, 50, 100, 500, 1000].
The data is stored in the .mat file: "data_double_pendulum_aghf_soln_state_constraints_one.mat"
"""

import os
import numpy as np
from scipy.io import loadmat
import unittest
import matplotlib.pyplot as plt

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder

# define all .mat data files for different timescaling factors
TIMESCALING_FACTORS = [0.01, 0.05, 0.1, 0.5, 1, 5, 10, 50, 100, 500, 1000]
DATA_FILES = [
    f"tests/matlab_files/data_double_pendulum_fullsolve_timescaling_{factor}.mat"
    for factor in TIMESCALING_FACTORS
]

class TestAghfSolnDoublePendulumActivatedStateConstraints(unittest.TestCase):
    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        self.fp_urdf = os.path.join(base_dir, "../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.timeout = 60
        self.method_name = "cvode"
        self.max_steps = 1e5
        self.ns_points = int(1e2)
        self.folder_store = "temp_store"
        self.fp_folder_store = os.path.join(base_dir, "tests/tests", self.folder_store)
        cleanup_folder(self.fp_folder_store)

    def load_data(self, data_file):
        """Load data from a single .mat file"""
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data = os.path.join(base_dir, data_file)
        self.data = loadmat(fp_data)
        self.N = int(self.data['NB'][0][0])
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')        
        self.p = int(self.data["p"][0][0])
        self.x0 = self.data["x0"].astype(dtype=np.double, order='F')
        self.xf = self.data["xf"].astype(dtype=np.double, order='F')
        self.s_span = self.data["s_span_timescaling"].reshape(-1).astype(dtype=np.double, order='F')
        self.k = self.data["k_timescaling"][0][0]
        self.chebnodes = self.data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        self.aps = self.data["aps"].reshape(-1).astype(dtype=np.double, order='F')
        self.q1_t = self.data["q1_t"].reshape(-1).astype(dtype=np.double, order='F')
        self.q2_t = self.data["q2_t"].reshape(-1).astype(dtype=np.double, order='F')
        self.q1d_t = self.data["q1d_t"].reshape(-1).astype(dtype=np.double, order='F')
        self.q2d_t = self.data["q2d_t"].reshape(-1).astype(dtype=np.double, order='F')
        self.dt = self.data["dt"][0][0]
        self.t = self.data["t"].reshape(-1).astype(dtype=np.double, order='F')
        self.abs_tol = self.data["abs_tol"][0][0]
        self.rel_tol = self.data["rel_tol"][0][0]
        self.init_ps_values = self.data["init_ps_values"].astype(dtype=np.double, order='F').reshape(-1)
        self.scaling = self.data["scaling_timescaling"][0][0]

        self.X0 = np.reshape(self.x0, newshape=(2*self.N, 1), order='F')
        self.Xf = np.reshape(self.xf, newshape=(2*self.N, 1), order='F')

    def run_test_with_data(self, data_file):
        """test run with a single .mat file"""
        self.load_data(data_file)

        pset = ParameterSetBase(
            self.p, self.N, self.X0, self.Xf, "test", self.s_span[-1], 
            self.k, self.abs_tol, self.rel_tol, self.method_name,
            self.max_steps, self.ns_points, self.j_type, self.fp_urdf
        )
        # Override init_ps_values with the values used in matlab. This functionality should be moved
        # to ParameterSetBase soon.
        pset.init_ps_values = self.init_ps_values

        res = Experiment.run_single_static(pset, self.timeout, mode="general", use_jacobian=False, scaling=self.scaling)
        res_jac = Experiment.run_single_static(pset, self.timeout, mode="general", use_jacobian=True, scaling=self.scaling)

        post_aghf = PostAghf(res)
        ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
        dt = self.dt
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)
        q_fin, qd_fin, _ = post_aghf.get_q_qd_qdd(ps_values_fin, t)

        # Increased the tolerance to 1e-3 because jacobian is not that accurate
        np.testing.assert_allclose(res.sol[-1, :], res_jac.sol[-1, :], atol=1e-3, rtol=1e-3)
        np.testing.assert_allclose(q_fin[:, 0], self.q1_t, atol=1e-3, rtol=1e-3)
        np.testing.assert_allclose(q_fin[:, 1], self.q2_t, atol=1e-3, rtol=1e-3)
        np.testing.assert_allclose(qd_fin[:, 0], self.q1d_t, atol=1e-3, rtol=1e-3)
        np.testing.assert_allclose(qd_fin[:, 1], self.q2d_t, atol=1e-3, rtol=1e-3)
        print("Test passed for timescaling within tolerance of 1e-3:", self.scaling)
        print("Time solve without jacobian: ", res.t_solve)
        print("Time solve jacobian with timescaling: ", res_jac.t_solve)
        print("")# newline

    def test_timescaling_factors(self):
        """run test with all .mat files"""
        for data_file in DATA_FILES:
            with self.subTest(data_file=data_file):
                self.run_test_with_data(data_file)

if __name__ == "__main__":
    unittest.main()
