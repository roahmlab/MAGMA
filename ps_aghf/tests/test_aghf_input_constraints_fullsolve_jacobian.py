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
        self.k = 100000
        self.c_cons = 50
        self.k_cons = 100 # NOTE: need small k_cons to show convergence of solutions, otherwise small differences become large enough to change jacobian fullsolve solution
        self.s_max = 1.0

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
        print("####### Running test_aghf_input_constraints_fullsolve_jacobian")
        pset = ParameterSetActivatedInput(p=self.p, N=self.N, X0=self.x0, Xf=self.xf, name=self.run_name, s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, method_name=self.method_name,
                                        max_steps=self.max_steps, ns_points=self.ns_points, j_type=self.j_type, fp_urdf=self.fp_urdf, c_cons=self.c_cons, k_cons=self.k_cons, u_lower=self.u_lower,
                                        u_upper=self.u_upper, q_traj=self.q_traj)

        result = Experiment.run_single_static(pset=pset, timeout=self.timeout, use_jacobian=False, print_debug=False)
        print("Time solve without jacobian: ", result.t_solve)
        result_jac = Experiment.run_single_static(pset=pset, timeout=self.timeout, use_jacobian=True, print_debug=False)
        print("Time solve with jacobian: ", result_jac.t_solve)

        np.testing.assert_allclose(result.sol[-1, :], result_jac.sol[-1, :], atol=2e-03)

        sol = result.sol
        post_aghf = PostAghf(result)
        ps_values = sol[-1, :]
        t_interp = np.linspace(-1, 1, int((2 / self.dt) + 1) )
        chebnodes = pset.cheb_t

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

        lam_ode_jac = lambda tau, x: ode_fwd_integrate(tau, x, U_sol_jac, t_interp, post_aghf_jac.model, X_aghf_t_jac, t_interp, k_pos, k_vel)
        x0_jac = post_aghf_jac.X0
        solution_jac = solve_ivp(lam_ode_jac, t_simul, x0_jac.squeeze(), method=method_name_int, t_eval=t_interp)
        U_actual_jac = np.zeros(shape=(t_interp.shape[0], post_aghf_jac.N))

        for ii in range(solution.y.shape[1]):
            U_actual_jac[ii, :] = get_u_curr(t_interp[ii], solution_jac.y[:, ii], U_sol_jac, t_interp, post_aghf_jac.model, X_aghf_t_jac, t_interp, k_pos, k_vel)

        
        do_plot = False

        # post processing: plotting
        if do_plot:

            num_cols = 4
            num_rows = math.ceil(post_aghf.N / num_cols)

            # plot trajectories - no jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
                ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
                ax.legend()

            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)

            plt.title("Trajectory No Jacobian")
            plt.tight_layout()
            plt.savefig("input_constraints_fullsolve_trajectory_no_jac.png")

            # plot trajectories - with jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf_jac.N):
                ax = axs[ii]
                ax.plot(solution_jac.t, solution_jac.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
                ax.plot(t_interp, X_aghf_t_jac[:, ii], label=f'AGHF solution q_{ii+1}')
                ax.legend()

            for ax in axs[post_aghf_jac.N:]:
                fig.delaxes(ax)

            plt.title("Trajectory With Jacobian")
            plt.tight_layout()
            plt.savefig("input_constraints_fullsolve_trajectory_with_jac.png")

            # plot velocities - no jacobian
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

            plt.title("Velocity No Jacobian")
            plt.tight_layout()
            plt.savefig("input_constraints_fullsolve_velocities_no_jac.png")

            # plot velocities - with jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf_jac.N):
                ax = axs[ii]
                idx = ii + post_aghf_jac.N
                ax.plot(solution_jac.t, solution_jac.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
                ax.plot(t_interp, X_aghf_t_jac[:, idx], label=f'AGHF solution qd_{ii+1}')
                ax.legend()
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            
            plt.title("Velocity With Jacobian")
            plt.tight_layout()
            plt.savefig("input_constraints_fullsolve_velocities_with_jac.png")

            # plot u - no jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
                ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
                ax.legend()

                ax.axhline(y=self.u_lower[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=self.u_upper[ii][0], linestyle="dashed", color="red", linewidth=0.5)

                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            
            plt.title("U No Jacobian")
            plt.tight_layout()
            plt.savefig("input_constraints_fullsolve_u_no_jac.png")

            # plot u - with jacobian
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf_jac.N):
                ax = axs[ii]
                ax.plot(solution_jac.t, U_actual_jac[:, ii], label=f'u{ii}: Actual/real')
                ax.plot(solution_jac.t, U_sol_jac[:, ii], label=f'u{ii}: extracted from AGHF solution')
                ax.legend()

                ax.axhline(y=self.u_lower[ii][0], linestyle="dashed", color="red", linewidth=0.5)
                ax.axhline(y=self.u_upper[ii][0], linestyle="dashed", color="red", linewidth=0.5)

                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf_jac.N:]:
                fig.delaxes(ax)
            
            plt.title("U With Jacobian")
            plt.tight_layout()
            plt.savefig("input_constraints_fullsolve_u_with_jac.png")


if __name__ == "__main__":
    unittest.main()









