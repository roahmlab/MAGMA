# fullsolve for input constraint endpoints
import unittest
from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt

from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr

class TestAghfInputConstraintsFullSolve(unittest.TestCase):

    def setUp(self):
        self.p = 7
        self.k = 1e1
        self.c_cons = 50
        self.k_cons = 1e9
        self.s_max = 1.0

        self.abs_tol = 1e-4
        self.rel_tol = 1e-4
        self.timeout = 200
        self.ns_points = 50
        self.run_name = "accel-constraints-endpoint-fullsolve"
        self.method_name = "cvode"
        self.max_steps = 1e8
        self.dt = 1e-2

        self.N = 5

        base_dir = os.path.join(os.path.dirname(__file__), "..")
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.fp_urdf = os.path.join(base_dir, "../AGHF_comparisons/urdfs/pendulums/pen-5.urdf")
        self.folder_scenarios = os.path.join(base_dir, "../AGHF_comparisons/RSS_PHLAME2_scenarios")
        self.scenario_name = f"scenario_pendulum_swingup_n_links=5"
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

        # accel limits
        self.a_max = np.array([1, 1]).reshape(-1, 1).astype(dtype=np.double, order='F')
        # self.a_max = np.array([])
        self.u_max = np.array([500, 200, 50, 30, 15]).reshape(-1, 1).astype(dtype=np.double, order='F')
        self.u_min = np.array([-50, -30]).reshape(-1, 1).astype(dtype=np.double, order='F')

        print("Parameters: ")
        print("p: ", self.p)
        print("s_max: ", self.s_max)
        print("k: ", self.k)

    def test_run(self):
        cons_flag = np.array([0, 0, 1, 1, 0, 0, 0, 0])
        # parameter set
        pset = ParameterSetActivated(p=self.p, N=self.N, X0=self.x0, Xf=self.xf, name=self.run_name, s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, method_name=self.method_name,
                                    max_steps=self.max_steps, ns_points=self.ns_points, j_type=self.j_type, fp_urdf=self.fp_urdf, cons_flag=cons_flag, scenario_name=self.run_name, 
                                    c_cons_accel_endpoint=self.c_cons, k_cons_accel_endpoint=self.k_cons, a_lower_accel_endpoint=-self.a_max, a_upper_accel_endpoint=self.a_max,
                                    c_cons_input_endpoint=self.c_cons, k_cons_input_endpoint=self.k_cons, u_lower_input_endpoint=-self.u_max, u_upper_input_endpoint=self.u_max,
                                    c_cons_input=self.c_cons, k_cons_input=self.k_cons, u_lower_input=-self.u_max, u_upper_input=self.u_max)


        result = Experiment.run_single_static(pset=pset, timeout=self.timeout, use_jacobian=True, print_debug=False)

        print(f"Finished solving in: {result.t_solve} seconds.")

        sol = result.sol
        post_aghf = PostAghf(result)
        ps_values = sol[-1, :]
        t_interp = np.linspace(-1, 1, int((2 / self.dt) + 1) )
        chebnodes = pset.cheb_t

        # analyze initial trajectory
        ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
        q_nodes_ini, qd_nodes_ini, qdd_nodes_ini = post_aghf.get_q_qd_qdd(ps_values_ini, pset.cheb_t)

        X_aghf_ini_t, Xd_aghf_ini_t = post_aghf.get_X_Xd_spec_t(ps_values_ini, t_interp)

        # post processing: compute u^2
        q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
        U_sol = post_aghf.compute_u_matrix(q, qd, qdd)

        if (self.N == 1):
            U_sol = U_sol.reshape(-1, 1)

        X_aghf_t, Xd_aghf_t = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
        u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, self.dt)
        print("u^2 of the AGHF solution: ", u_sq_aghf)

        # post processing: forward simulate the AGHF solution
        k_pos = 100
        k_vel = 100
        method_name_int = 'BDF'
        lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
        x0 = post_aghf.X0
        t_simul = [t_interp[0], t_interp[-1]]
        solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=method_name_int, t_eval=t_interp)
        U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

        for ii in range(solution.y.shape[1]):
            U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)

        num_cols = 4
        num_rows = math.ceil(post_aghf.N / num_cols)

        do_plot = True
        
        if do_plot:

            # plot solution trajectories
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
                ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
                ax.legend()

            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)


            plt.tight_layout()
            plt.savefig(f"accel_endpoint_solution_trajectory.png")

            # plot velocities
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                idx = ii + post_aghf.N
                ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
                ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
                ax.legend()
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig(os.path.join(f"accel_endpoint_solution_velocity.png"))

            # plot initial a
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                # import ipdb; ipdb.set_trace()
                ax.plot(chebnodes, qdd_nodes_ini[:, ii], label=f'a{ii}: extracted from AGHF solution')
                ax.legend()

                ax.axhline(y=-self.a_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=self.a_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)

                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig(f"accel_endpoint_initial_a.png")

        #     # plot initial trajectories
        #     fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
        #     axs = axs.flatten()
        #     for ii in range(post_aghf.N):
        #         ax = axs[ii]
        #         ax.plot(t_interp, X_aghf_ini_t[:, ii], label=f'AGHF initial solution q_{ii+1}')
        #         ax.legend()

        #     for ax in axs[post_aghf.N:]:
        #         fig.delaxes(ax)

        #     plt.tight_layout()
        #     plt.savefig(os.path.join(fp_plots, f"accel_endpoint_initial_trajectory.png"))

            # plot solution a
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                # import ipdb; ipdb.set_trace()
                ax.plot(solution.t, qdd[:, ii], label=f'a{ii}: extracted from AGHF solution')
                ax.legend()

                ax.axhline(y=-self.a_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=self.a_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)

                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig(f"accel_endpoint_solution_a.png")

        #     # plot initial trajectories
        #     fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
        #     axs = axs.flatten()
        #     for ii in range(post_aghf.N):
        #         ax = axs[ii]
        #         ax.plot(t_interp, X_aghf_ini_t[:, ii], label=f'AGHF initial solution q_{ii+1}')
        #         ax.legend()

        #     for ax in axs[post_aghf.N:]:
        #         fig.delaxes(ax)


        #     plt.tight_layout()
        #     plt.savefig(f"input_endpoint_initial_trajectory.png")

        #     # plot initial u
        #     fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
        #     axs = axs.flatten()
        #     for ii in range(post_aghf.N):
        #         ax = axs[ii]
        #         ax.scatter(chebnodes, U_nodes_ini[:, ii], label=f'initial u{ii}: extracted from AGHF solution')
        #         ax.legend()

        #         ax.axhline(y=-self.u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        #         ax.axhline(y=self.u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)

        #         for node in chebnodes:
        #             ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
        #     for ax in axs[post_aghf.N:]:
        #         fig.delaxes(ax)
        #     plt.tight_layout()
        #     plt.savefig(f"input_endpoint_initial_u.png")

if __name__ == "__main__":
    unittest.main()
