# fullsolve for input constraint endpoints
import unittest
from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt

from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedInputEndpoint, ParameterSetActivated
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr

class TestAghfInputConstraintsFullSolve(unittest.TestCase):

    def setUp(self):
        self.p = 11
        self.k = 1e8
        self.c_cons = 50
        self.k_cons = 1e3
        self.s_max = 1.0

        self.abs_tol = 1e-4
        self.rel_tol = 1e-4
        self.timeout = 200
        self.ns_points = 50
        self.run_name = "input-constraints-endpoint-fullsolve"
        self.method_name = "cvode"
        self.max_steps = 1e8
        self.dt = 1e-2

        self.N = 2

        base_dir = os.path.join(os.path.dirname(__file__), "..")
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.fp_urdf = os.path.join(base_dir, "../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.folder_scenarios = os.path.join(base_dir, "../AGHF_comparisons/RSS_PHLAME2_scenarios")
        self.scenario_name = f"scenario_pendulum_swingup_n_links=2"
        self.scenario_file = os.path.join(self.folder_scenarios, f"{self.scenario_name}.mat")

        self.data_scenario = loadmat(self.scenario_file)

        # q
        self.q_traj = self.data_scenario['q_traj'].astype(dtype=np.double, order='F')
        self.q_start = self.q_traj[0, :].reshape(self.N, 1)
        self.q_end = self.q_traj[-1, :].reshape(self.N, 1)

        # qdot
        self.qd_start = self.data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(self.N, 1)
        self.qd_end = self.data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(self.N, 1)

        # x = [q,qdot]
        self.x0 = np.concatenate((self.q_start, self.qd_start)).astype(dtype=np.double, order='F')
        self.xf = np.concatenate((self.q_end, self.qd_end)).astype(dtype=np.double, order='F')

        # input limits
        self.u_max = np.array([30, 30]).reshape(-1, 1).astype(dtype=np.double, order='F')
        self.u_min = np.array([-30, -30]).reshape(-1, 1).astype(dtype=np.double, order='F')

        print("Parameters: ")
        print("p: ", self.p)
        print("s_max: ", self.s_max)
        print("k: ", self.k)

    def test_run(self):

        pset = ParameterSetActivated(p=self.p, N=self.N, X0=self.x0, Xf=self.xf, name=self.run_name, s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, method_name=self.method_name,
                                    max_steps=self.max_steps, ns_points=self.ns_points, j_type=self.j_type, fp_urdf=self.fp_urdf, cons_flag=np.array([0, 0, 1, 1, 0, 0, 0, 0]), scenario_name=self.scenario_name,
                                    c_cons_input=self.c_cons, k_cons_input=self.k_cons, u_lower_input=self.u_min, u_upper_input=self.u_max,
                                    c_cons_input_endpoint=self.c_cons, k_cons_input_endpoint=self.k_cons, u_lower_input_endpoint=self.u_min, u_upper_input_endpoint=self.u_max, 
                                    q_traj=self.q_traj)

        result = Experiment.run_single_static(pset=pset, timeout=self.timeout, mode="phase1", use_jacobian=False, print_debug=False)

        print(f"Finished solving in: {result.t_solve} seconds.")

        sol = result.sol
        post_aghf = PostAghf(result)
        ps_values = sol[-1, :]
        t_interp = np.linspace(-1, 1, int((2 / self.dt) + 1) )
        chebnodes = pset.cheb_t

        ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
        ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)

        q_nodes_ini, qd_nodes_ini, qdd_nodes_ini = post_aghf.get_q_qd_qdd(ps_values_ini, pset.cheb_t)
        U_nodes_ini = post_aghf.compute_u_matrix(q_nodes_ini, qd_nodes_ini, qdd_nodes_ini)

        q_nodes_fin, qd_nodes_fin, qdd_nodes_fin = post_aghf.get_q_qd_qdd(ps_values, pset.cheb_t)
        U_nodes_fin = post_aghf.compute_u_matrix(q_nodes_fin, qd_nodes_fin, qdd_nodes_fin)

        if (self.N == 1):
            U_nodes_ini = U_nodes_ini.reshape(-1, 1)


        do_plot = False

        # post processing: plotting
        if do_plot:

            num_cols = 4
            num_rows = math.ceil(post_aghf.N / num_cols)

            # plot initial u
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.scatter(chebnodes, U_nodes_ini[:, ii], label=f'initial u{ii}: extracted from AGHF solution')
                ax.legend()
                ax.axhline(y=self.u_min[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=self.u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig(f"input_constraints_phase1_initial.png")


            #plot final u
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.scatter(chebnodes, U_nodes_fin[:, ii], label=f'final u{ii}: extracted from AGHF solution')
                ax.legend()
                ax.axhline(y=self.u_min[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=self.u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig(f"input_constraints_phase1_post_phase1.png")


       



if __name__ == "__main__":
    unittest.main()
