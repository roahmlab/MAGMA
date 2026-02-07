
"""
We solve the AGHF for the double pendulum with obstacle constraints.
The obstacles are assumed to be spheres.

This test case is modified from test_double_pendulum_obstacles_fullsolve.py

We use the parameters produced by the matlab script:
    new_pseudo_spectral/matlab/double_pendulum_ps_and_ds/dp_sphere_constraints_gen_param.m
and stored in the .mat file:
    fp_data = "../../psaghf/tests/matlab_files/data_double_pendulum_aghf_soln_sphere_constraints.mat";
"""

import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest
from matplotlib.patches import Circle

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder


class TestAghfDoublePendulumActivatedSphereConstraint(unittest.TestCase):
    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data = os.path.join(base_dir, "tests/matlab_files/data_double_pendulum_aghf_soln_sphere_constraints.mat")
        self.data = loadmat(fp_data)
        self.fp_urdf = os.path.abspath( os.path.join(base_dir,"urdfs/pendulums/pen-2.urdf"))
        self.N = int(self.data['NB'][0][0])
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')        
        self.p = int( self.data["N"][0][0] )

        self.x0 = self.data["x0"].astype(dtype=np.double, order='F')
        self.xf = self.data["xf"].astype(dtype=np.double, order='F')
        self.s_span = self.data["s_span"].reshape(-1).astype(dtype=np.double, order='F')
        self.k = self.data["K"][0][0]
        self.c_cons = self.data["c_cons"][0][0]
        self.chebnodes = self.data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        self.k_cons = self.data["k_cons"][0][0]
        self.obs_mat = self.data["obs_mat_values"].astype(dtype=np.double, order='F').T # transpose required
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
        
        self.method_name = "cvode"
        self.max_steps = int(1e7)
        self.ns_points = int(1e2)
        self.X0 = np.reshape(self.x0, newshape=(2*self.N, 1), order='F')
        self.Xf = np.reshape(self.xf, newshape=(2*self.N, 1), order='F')

        # Parameters for Experiment
        self.timeout = 60
        print_debug = False

    def test_run(self):
        print("####### Running test_run_single_static_phase1_phase2_obs_skip_phase1.py")
        pset = ParameterSetActivatedSimpleSphere(self.p, self.N, self.X0, self.Xf, "test", self.s_span[-1], 
                                    self.k, self.abs_tol, self.rel_tol, self.method_name, 
                                    self.max_steps, self.ns_points, self.j_type, self.fp_urdf,
                                    self.c_cons, self.k_cons, self.obs_mat, scenario_name=None)

        pset.init_ps_values = self.init_ps_values
        
        res_phase1_phase2 = Experiment.run_single_static_phase1_phase2(pset, self.timeout, mode="general", use_jacobian=False)
        res = Experiment.run_single_static(pset, self.timeout, mode="general", use_jacobian=False)
        np.testing.assert_allclose(res_phase1_phase2.sol, res.sol, atol=1e-6)

if __name__ == "__main__":
    unittest.main()