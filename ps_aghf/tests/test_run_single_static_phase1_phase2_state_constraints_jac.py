"""

this is not a good example

We solve the AGHF for the double pendulum with state constraints activated, the barrier has the form
b_i(x) = k_cons * g_i(x)^2 * S(g_i(x)) 
where g_i(x) is an inequality constraint, and S(g_i(x)) is the step function(or activation function).
We use the parameters from matlab produced by the script "dp_state_constraints_gen_param.m"
and stored in the .mat file: "data_double_pendulum_aghf_soln_state_constraints.mat"


we need to choose the parameters carefully, a too small k_cons( = 50) will fail phase1, 
while a too large k_cons(10000) will make the solver unstable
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

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedState
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder


class TestAghfSolnDoublePendulumActivatedStateConstraints(unittest.TestCase):
    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        fp_data = os.path.join(base_dir, "tests/matlab_files/data_dp_state_constraint_fullsolve_phase1.mat")
        self.data = loadmat(fp_data)
        self.fp_urdf = os.path.abspath( os.path.join(base_dir,"urdfs/pendulums/pen-2.urdf"))
        self.N = int(self.data['NB'][0][0])
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')        
        self.p = int( self.data["p"][0][0] )

        self.x0 = self.data["x0"].astype(dtype=np.double, order='F')
        self.xf = self.data["xf"].astype(dtype=np.double, order='F')
        self.s_span = self.data["s_span_ph1"].reshape(-1).astype(dtype=np.double, order='F')
        self.k = self.data["k_ph1"][0][0]
        self.k = 1000
        self.c_cons = self.data["c_cons_ph1"][0][0]
        self.chebnodes = self.data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        # self.k_cons = self.data["k_cons_ph1"][0][0]
        self.k_cons = 1000
        # self.x_max = self.data["x_max"].reshape(-1).astype(dtype=np.double, order='F')
        self.x_max = np.array([50, 50, 2, 1]).astype(dtype=np.double, order='F') # when 5 = 2, it collapse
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
        self.max_steps = 1e5
        self.ns_points = int(1e2)
        self.X0 = np.reshape(self.x0, newshape=(2*self.N, 1), order='F')
        self.Xf = np.reshape(self.xf, newshape=(2*self.N, 1), order='F')

        # Parameters for Experiment
        self.timeout = 60
        print_debug = False
        
        # self.psets_single = [ 
        #     ParameterSetActivatedState(self.p, self.N, self.X0, self.Xf, "test", self.s_span[-1], 
        #                                self.k, self.abs_tol, self.rel_tol, self.method_name, 
        #                                self.max_steps, self.ns_points, self.j_type, self.fp_urdf,
        #                                self.c_cons, self.k_cons, -self.x_max, self.x_max) 
        #     ]
        # self.experiment = Experiment(self.psets_single, timeout, print_debug, False, self.fp_folder_store)

    def test_run(self):
        print("####### Running test_double_pendulum_state_constraints_fullsolve")
        # breakpoint()
        
        pset = ParameterSetActivatedState(self.p, self.N, self.X0, self.Xf, "test", self.s_span[-1], 
                                    self.k, self.abs_tol, self.rel_tol, self.method_name, 
                                    self.max_steps, self.ns_points, self.j_type, self.fp_urdf,
                                    self.c_cons, self.k_cons, -self.x_max, self.x_max)
        # Override init_ps_values with the values used in matlab. This functionality should be moved
        # to ParameterSetBase soon.
        pset.init_ps_values = self.init_ps_values

        # aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type)
        # aghf_wrapper.set_activated_state_limits(pset.x_lower, pset.x_upper, pset.c_cons, 
        #                                                  pset.k_cons)
        # transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf) # only using the encoder and decoder
        # X_init = transformer.encode(pset.init_ps_values)

        # flag = aghf_wrapper.constraints_checker(X_init, X_init)

        # g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()
        # for i, node in enumerate(g_value_for_upper_and_lower):
        #     print(f"\nfor {i}th node:")
        #     print(node)

        # breakpoint()
        res = Experiment.run_single_static_phase1_phase2(pset, self.timeout, mode="general", use_jacobian=True)
        post_aghf = PostAghf(res)

        ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
        ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
        dt = self.dt
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        # q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t)
        q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t)

        # np.testing.assert_allclose(q_fin[:, 0], self.q1_t, atol=1e-6)
        # np.testing.assert_allclose(q_fin[:, 1], self.q2_t, atol=1e-6)
        # np.testing.assert_allclose(qd_fin[:, 0], self.q1d_t, atol=1e-6)
        # np.testing.assert_allclose(qd_fin[:, 1], self.q2d_t, atol=1e-6)

        do_plot = False

        if do_plot:

            ## Plot q_fin, qd_fin in a 2x2 plot
            fig, axs = plt.subplots(2, 2, sharex=True)  # 2x2 subplots sharing the x-axis
            plt.xlabel("Time")
            axs[0, 0].plot(t, q_fin[:, 0], label="phase2")
            axs[0, 0].plot(self.t, self.q1_t, label="phase1")
            axs[0, 0].legend()
            axs[0, 0].grid()
            axs[0, 0].set_ylabel("q1")

            axs[0, 1].plot(t, q_fin[:, 1], label="phase2")
            axs[0, 1].plot(self.t, self.q2_t, label="phase1")
            axs[0, 1].legend()
            axs[0, 1].grid()
            axs[0, 1].set_ylabel("q2")

            axs[1, 0].plot(t, qd_fin[:, 0], label="phase2")
            axs[1, 0].plot(self.t, self.q1d_t, label="phase1")
            axs[1, 0].legend()
            axs[1, 0].grid()
            axs[1, 0].set_ylabel("q1 dot")


            axs[1, 1].plot(t, qd_fin[:, 1], label="phase2")
            axs[1, 1].plot(self.t, self.q2d_t, label="phase1")
            axs[1, 1].legend()
            axs[1, 1].grid()
            axs[1, 1].set_ylabel("q2 dot")


            plt.legend()
            # plt.savefig("test_run_single_static_phase1_phase2_state_constraints_jac.png")
            

if __name__ == "__main__":
    unittest.main()