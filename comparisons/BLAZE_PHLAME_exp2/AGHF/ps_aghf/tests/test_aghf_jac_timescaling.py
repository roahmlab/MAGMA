# fullsolve for input constraints
import unittest
from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt

from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedInput
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr

class TestAghfInputConstraintsFullSolve(unittest.TestCase):

    def setUp(self):
        self.p = 7
        self.k = 1e6
        self.c_cons = 50
        self.k_cons = 1e4 # NOTE: need small k_cons to show convergence of solutions, otherwise small differences become large enough to change jacobian fullsolve solution
        self.s_max = 1

        self.abs_tol = 1e-4
        self.rel_tol = 1e-4
        self.timeout = 200
        self.ns_points = 50
        self.run_name = "input-constraints-fullsolve"
        self.method_name = "cvode"
        self.max_steps = 1e8
        self.dt = 1e-2

        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        self.fp_urdf = os.path.join(base_dir, "../AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
        self.folder_scenarios = os.path.join(base_dir, "../AGHF_comparisons/pendulum_saved_worlds/pearllin")
        self.scenario_name = f"scenario_1_no_obs"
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

        # input constraints
        self.u_lower = np.array([-40, -30]).reshape(-1, 1).astype(dtype=np.double, order='F')
        self.u_upper = np.array([40, 30]).reshape(-1, 1).astype(dtype=np.double, order='F')

        print("Parameters: ")
        print("p: ", self.p)
        print("s_max: ", self.s_max)
        print("k: ", self.k)

    def test_run(self):
        # set parameters, solve the AGHF
        print("####### Running test_aghf_input_constraints_fullsolve_jacobian_scaling")
        scaling = 5.0
        pset = ParameterSetActivatedInput(p=self.p, N=self.N, X0=self.x0, Xf=self.xf, name=self.run_name, s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, method_name=self.method_name,
                                        max_steps=self.max_steps, ns_points=self.ns_points, j_type=self.j_type, fp_urdf=self.fp_urdf, c_cons=self.c_cons, k_cons=self.k_cons, u_lower=0.25 * self.u_lower,
                                        u_upper=0.25 * self.u_upper, q_traj=self.q_traj)
        # breakpoint()
        result = Experiment.run_single_static(pset=pset, timeout=self.timeout, use_jacobian=False, print_debug=False, scaling = scaling)
        print("Time solve without jacobian: ", result.t_solve)
        result_jac = Experiment.run_single_static(pset=pset, timeout=self.timeout, use_jacobian=True, print_debug=False, scaling = scaling)
        print("Time solve with jacobian: ", result_jac.t_solve)

        # np.testing.assert_allclose(result.sol[-1, :], result_jac.sol[-1, :], atol=2e-03)

        sol = result.sol
        post_aghf = PostAghf(result)
        ps_values = sol[-1, :]
        ps_values_init = sol[0, :]
        t_interp = np.linspace(-1, 1, int((2 / self.dt) + 1) )
        chebnodes = pset.cheb_t

        q_init, qd_init, qdd_init = post_aghf.get_q_qd_qdd(ps_values_init, t_interp)
        U_init = post_aghf.compute_u_matrix(q_init, qd_init, qdd_init)

        # post processing: compute u^2
        q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
        U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
        X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
        u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, self.dt)
        print("u^2 of the AGHF solution: ", u_sq_aghf)

        jac_sol = result_jac.sol
        post_aghf_jac = PostAghf(result_jac)
        ps_values_jac = jac_sol[-1, :]
        q_jac, qd_jac, qdd_jac = post_aghf_jac.get_q_qd_qdd(ps_values_jac, t_interp)
        U_sol_jac = post_aghf_jac.compute_u_matrix(q_jac, qd_jac, qdd_jac)
        X_aghf_t_jac, _ = post_aghf_jac.get_X_Xd_spec_t(ps_values_jac, t_interp)
        u_sq_aghf_jac, _ = post_aghf_jac.compute_u_sq(q_jac, qd_jac, qdd_jac, self.dt)
        print("u^2 of the jac AGHF solution: ", u_sq_aghf_jac)
        
        do_plot = True

        # post processing: plotting
        if do_plot:

            num_cols = 4
            num_rows = math.ceil(post_aghf.N / num_cols)

            # plot trajectories - no jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(scaling * t_interp, X_aghf_t_jac[:, ii], label=f'jac q_{ii+1}')
                ax.plot(scaling * t_interp, X_aghf_t[:, ii], label=f'no jac q_{ii+1}')
                ax.legend()

            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)

            plt.title("Trajectory")
            plt.tight_layout()
            plt.savefig(f"input_constraints_fullsolve_trajectory_{scaling}.png")

            # plot velocities - no jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                idx = ii + post_aghf.N
                ax.plot(scaling * t_interp, X_aghf_t_jac[:, idx], label=f'jac qd_{ii+1}')
                ax.plot(scaling * t_interp, X_aghf_t[:, idx], label=f'no jac qd_{ii+1}')
                ax.legend()
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)

            plt.title("Velocity")
            plt.tight_layout()
            plt.savefig(f"input_constraints_fullsolve_velocities_{scaling}.png")


            # plot u - no jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(scaling * t_interp, U_init[:, ii], label=f'u{ii}: init u')
                ax.plot(scaling * t_interp, U_sol_jac[:, ii], label=f'u{ii}: jac u')
                ax.plot(scaling * t_interp, U_sol[:, ii], label=f'u{ii}: no jac u')
                ax.legend()
                ax.axhline(y=0.25 * self.u_lower[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=0.25 * self.u_upper[ii][0], linestyle="dashed", color="red", linewidth=0.5)

                for node in chebnodes:
                    ax.axvline(x=scaling * node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf_jac.N:]:
                fig.delaxes(ax)
            
            plt.title("U")
            plt.tight_layout()
            plt.savefig(f"input_constraints_fullsolve_u_{scaling}.png")


if __name__ == "__main__":
    unittest.main()









