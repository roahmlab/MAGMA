
"""
We solve the AGHF for the double pendulum with obstacle constraints.
The obstacles are assumed to be spheres.

We use the parameters produced by the matlab script:
    new_pseudo_spectral/matlab/double_pendulum_ps_and_ds/dp_sphere_constraints_gen_param.m
and stored in the .mat file:
    fp_data = "../../psaghf/tests/matlab_files/data_double_pendulum_aghf_soln_sphere_constraints.mat";

    the event is happening in x-z plane
"""

import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb
import pinocchio as pin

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
        fp_data = os.path.join(os.getcwd(), "matlab_files/data_double_pendulum_obs_fullsolve_phase1.mat")
        self.data = loadmat(fp_data)
        self.fp_urdf = os.path.abspath("../../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.model = pin.buildModelFromUrdf(self.fp_urdf)
        self.data_m = self.model.createData()
        self.N = int(self.data['NB'][0][0])
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')        
        self.p = int( self.data["p"][0][0] )

        self.x0 = self.data["x0"].astype(dtype=np.double, order='F')
        self.xf = self.data["xf"].astype(dtype=np.double, order='F')
        self.s_span = self.data["s_span_ph1"].reshape(-1).astype(dtype=np.double, order='F')
        self.k = self.data["k_ph1"][0][0]
        self.c_cons = self.data["c_cons_ph1"][0][0]
        self.chebnodes = self.data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        self.k_cons = self.data["k_cons_ph1"][0][0]
        self.obs_mat = self.data["obstacles"].astype(dtype=np.double, order='F') # transpose required !!! this is not required anymore
        # need to modify the obstacle
        # self.obs_mat = np.array([-0.98, 0, 0.14, 0.3]).reshape(1, -1)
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
        folder_store = "temp_store"
        self.fp_folder_store = os.path.join(os.getcwd(), "tests", folder_store)
        cleanup_folder(self.fp_folder_store)

    def test_run(self):
        # rm the scenario_idx, set scenario_name = None
        pset = ParameterSetActivatedSimpleSphere(self.p, self.N, self.X0, self.Xf, "test", self.s_span[-1], 
                                    self.k, self.abs_tol, self.rel_tol, self.method_name, 
                                    self.max_steps, self.ns_points, self.j_type, self.fp_urdf,
                                    self.c_cons, self.k_cons, self.obs_mat, scenario_name=None)

        pset.init_ps_values = self.init_ps_values
        # breakpoint()
        # changed mode from general to phase1
        
        # because pset is of type ParameterSetActivatedSimpleSphere, in run_single_static AGHF constructor, it will call self.aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons, pset.k_cons)
        # goto goto ps_aghf/src/ps_aghf/aghf.py line 69 - 77 for reference
        res = Experiment.run_single_static(pset, self.timeout, mode="phase1", use_jacobian=False)
        print("Time solve: ", res.t_solve)
        post_aghf = PostAghf(res)

        ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
        ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)

        dt = self.dt
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        # q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t)
        # q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t)
        # q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_fin, t)

        q_ini_cheb, qd_ini_cheb, qdd_ini_cheb = post_aghf.get_q_qd_qdd(ps_values_ini, self.chebnodes)
        q_fin_cheb, qd_fin_cheb, qdd_fin_cheb = post_aghf.get_q_qd_qdd(ps_values_fin, self.chebnodes)

        x_max = np.array([1.3, 1, 2, 1])

        print("\nchecking initial guess:")
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type)
        aghf_wrapper.set_activated_state_limits(-x_max, x_max, self.c_cons, self.k_cons)
        x_ini = np.array(np.concatenate((q_ini_cheb, qd_ini_cheb), axis=1), order='F')
        xd_ini = np.array(np.concatenate((qd_ini_cheb, qdd_ini_cheb), axis=1), order='F')
        flag = aghf_wrapper.constraints_checker(x_ini, xd_ini)
        
        g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()

        for i, node in enumerate(g_value_for_upper_and_lower):
            print(f"\nfor {i}th node:")
            print(node)

        if (flag):
            print("All clear, no node is vilolating the state limits.\n")
        else:
            print("State limits violated.\n")

        print("checking final trajectory:")
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type)
        aghf_wrapper.set_activated_state_limits(-x_max, x_max, self.c_cons, self.k_cons)
        x_fin = np.array(np.concatenate((q_fin_cheb, qd_fin_cheb), axis=1), order='F')
        xd_fin = np.array(np.concatenate((qd_fin_cheb, qdd_fin_cheb), axis=1), order='F')
        flag = aghf_wrapper.constraints_checker(x_fin, xd_fin)

        g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()
        for i, node in enumerate(g_value_for_upper_and_lower):
            print(f"\nfor {i}th node:")
            print(node)
        if (flag):
            print("All clear, no node is vilolating the state limits.\n")
        else:
            print("State limits violated.\n")
        

if __name__ == "__main__":
    unittest.main()