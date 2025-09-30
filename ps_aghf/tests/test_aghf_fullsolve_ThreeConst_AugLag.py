# fullsolve for state constraints ALM
import unittest
from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import ipdb
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedCompositeALM    # this gotta go
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
import cProfile
import pstats
from pstats import SortKey

class TestAghfDoublePendulumActivatedStateConstraint(unittest.TestCase):
    def setUp(self):
        self.run_name = "double-pendulum-swingup-ALM-fullsolve-state-constraints"
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        
        # Load state constraints data file
        fp_data = os.path.join(base_dir, "tests/matlab_files/data_double_pendulum_ALM_fullsolve_Phase1AndPhase2.mat")
        self.data = loadmat(fp_data)
        self.fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/pendulums/pen-2.urdf"))
        self.N = int(self.data['NB'][0][0])
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')        
        self.p = int(self.data["p"][0][0])

        self.x0 = self.data["x0"].astype(dtype=np.double, order='F')
        self.xf = self.data["xf"].astype(dtype=np.double, order='F')
        self.s_span = self.data["s_span_alm"].reshape(-1).astype(dtype=np.double, order='F')
        self.s_max = self.s_span[1]
        self.k = self.data["k_alm"][0][0]
        self.c_cons = self.data["c_cons_alm"][0][0]
        self.chebnodes = self.data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        self.k_cons_input = self.data["k_cons_input"][0][0]
        self.k_cons_state = self.data["k_cons_state"][0][0]
        self.k_cons_obs = self.data["k_cons_obs"][0][0]
        
        
        # Load constraints
        self.state_lower = self.data["x_cmin"].astype(dtype=np.double, order='F')  # [4 × 1]
        self.state_upper = self.data["x_cmax"].astype(dtype=np.double, order='F')  # [4 × 1]

        self.u_lower = np.array([-20, -15]).reshape(-1,1).astype(dtype=np.double, order='F')
        self.u_upper = np.array([20, 15]).reshape(-1,1).astype(dtype=np.double, order='F')

        self.obstacles_info = self.data["obstacles"].astype(dtype=np.double, order='F')  # [num_obstacles × 4]
        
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
        self.print_debug = False
        self.folder_store = "temp_store"

        print(f"State limits:")
        print(f"  Lower: {self.state_lower.flatten()}")
        print(f"  Upper: {self.state_upper.flatten()}")

    def test_run_ALM(self):
        # Use state constraints parameter set

        # constraint_list = [
        #     {
        #         "type": "input",
        #         "u_lower": self.u_lower,
        #         "u_upper": self.u_upper,
        #         "c_cons": self.c_cons,
        #         "k_cons": self.k_cons_input
        #     },
        #     {
        #         "type": "state",
        #         "x_lower": self.state_lower,
        #         "x_upper": self.state_upper,
        #         "c_cons": self.c_cons,
        #         "k_cons": self.k_cons_state
        #     },
        #     {
        #         "type": "obstacles",
        #         "obstacles_info": self.obstacles_info,
        #         "c_cons": self.c_cons,
        #         "k_cons": self.k_cons_obs
        #     }
        # ]
        
        # problematic one 
        constraint_list = [
            {
                "type": "state",
                "x_lower": self.state_lower,
                "x_upper": self.state_upper,
                "c_cons": self.c_cons,
                "k_cons": self.k_cons_state
            },
            {
                "type": "input",
                "u_lower": self.u_lower,
                "u_upper": self.u_upper,
                "c_cons": self.c_cons,
                "k_cons": self.k_cons_input
            },
            {
                "type": "obstacles",
                "obstacles_info": self.obstacles_info,
                "c_cons": self.c_cons,
                "k_cons": self.k_cons_obs
            }
        ]
        ipdb.set_trace()
        # constraint_list = [
            
        #     {
        #         "type": "obstacles",
        #         "obstacles_info": self.obstacles_info,
        #         "c_cons": self.c_cons,
        #         "k_cons": self.k_cons_obs
        #     },
        #     {
        #         "type": "state",
        #         "x_lower": self.state_lower,
        #         "x_upper": self.state_upper,
        #         "c_cons": self.c_cons,
        #         "k_cons": self.k_cons_state
        #     },
        #     {
        #         "type": "input",
        #         "u_lower": self.u_lower,
        #         "u_upper": self.u_upper,
        #         "c_cons": self.c_cons,
        #         "k_cons": self.k_cons_input
        #     }
        # ]
        pset = ParameterSetActivatedCompositeALM(
            p=self.p, N=self.N, X0=self.X0, Xf=self.Xf, name=self.run_name, 
            s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, 
            method_name=self.method_name, max_steps=self.max_steps, ns_points=self.ns_points, 
            j_type=self.j_type, fp_urdf=self.fp_urdf,
            constraint_list=constraint_list  # Pass the constraint configuration
        )
        # Print constraint summary
        
        
        parameter_sets_ph2 = [pset] 
        
        # solve the AGHF
        experiment = Experiment(
            parameter_sets_ph2=parameter_sets_ph2,
            timeout=self.timeout,
            print_debug=self.print_debug, 
            folder_store=self.folder_store
        )
        # profiler = cProfile.Profile()
    
        # # Start profiling
        # profiler.enable()
        #result_states, result_multipliers = experiment.run_ALM(pset, mode="ALM", use_jacobian=False, return_separate_results=True)
        result_states, result_multipliers = experiment.run_ALM_two_phase(
            pset, 
            pset_ph1=None,  # Will use copy of pset
            mode="ALM", 
            use_jacobian=False, 
            skip_ph1=False,  # Set to True to skip Phase 1 if desired
            force_ph2=True, # Set to True to force Phase 2 even if Phase 1 fails
            return_separate_results=True,
            phase1_only=False
        )
        # profiler.disable()
        # # Save and display results
        # profiler.dump_stats('alm_profile.prof')
        
        # # Print stats to console
        # stats = pstats.Stats(profiler)
        # stats.sort_stats(SortKey.CUMULATIVE)
        # stats.print_stats(20)  # Top 20 functions
        
        # # Print specific functions you care about
        # stats.print_stats('.*rhs.*')  # All RHS-related functions
        # stats.print_stats('.*compute_derivatives.*')  # All derivative functions
        
        print(f"Finished solving in: {result_states.t_solve} seconds.")
        ipdb.set_trace()
        #ipdb.set_trace()
        post_aghf = PostAghf(result_states)
        sol = result_states.sol
        ps_values = sol[-1, :]
        t_interp = np.linspace(-1, 1, int((2 / self.dt) + 1) )
        chebnodes = pset.cheb_t

        # post processing: compute u^2
        q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
        U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
        X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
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

        plt.figure(figsize=(10, 6))
        plt.plot(self.t, U_sol[:, 0], label='Column 0')
        plt.plot(self.t, U_sol[:, 1], label='Column 1')
        plt.xlabel('Time')
        plt.ylabel('U_sol')
        plt.legend()
        plt.grid(True)
        plt.tight_layout()
        plt.savefig("cpp_controlComp_ALL", dpi=300, bbox_inches='tight')
        
        do_plot = True
        assert np.allclose(t_interp, self.t), "MATLAB and C++ time bases are mismatched!"
        a = np.max(np.abs(X_aghf_t - np.vstack((self.q1_t, self.q2_t, self.q1d_t, self.q2d_t)).T))
        print(f"Trajectory difference from MATLAB: {a}\n")

        if do_plot:
            num_cols = 4
            num_rows = math.ceil(post_aghf.N / num_cols)

            # C++ vs MATLAB Subplot
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(15, 10))
            axs = axs.flatten()
            axs[0].plot(self.t, self.q1_t, 'b-', label='MATLAB q1', linewidth=2)
            axs[0].plot(self.t, X_aghf_t[:, 0], 'r--', label='C++  q1', linewidth=2)
            axs[0].set_xlabel('Time')
            axs[0].set_ylabel('q1')
            axs[0].set_title('Position q1 Comparison')
            axs[0].legend()
            axs[0].grid(True)

            # Plot q2
            axs[1].plot(self.t, self.q2_t, 'b-', label='MATLAB q2', linewidth=2)
            axs[1].plot(self.t, X_aghf_t[:, 1], 'r--', label='C++  q2', linewidth=2)
            axs[1].set_xlabel('Time')
            axs[1].set_ylabel('q2')
            axs[1].set_title('Position q2 Comparison')
            axs[1].legend()
            axs[1].grid(True)

            # Plot q1_dot
            axs[2].plot(self.t, self.q1d_t, 'b-', label='MATLAB q1_dot', linewidth=2)
            axs[2].plot(self.t, X_aghf_t[:, 2], 'r--', label='C++  q1_dot', linewidth=2)
            axs[2].set_xlabel('Time')
            axs[2].set_ylabel('q1_dot')
            axs[2].set_title('Velocity q1_dot Comparison')
            axs[2].legend()
            axs[2].grid(True)

            # Plot q2_dot
            axs[3].plot(self.t, self.q2d_t, 'b-', label='MATLAB q2_dot', linewidth=2)
            axs[3].plot(self.t, X_aghf_t[:, 3], 'r--', label='C++  q2_dot', linewidth=2)
            axs[3].set_xlabel('Time')
            axs[3].set_ylabel('q2_dot')
            axs[3].set_title('Velocity q2_dot Comparison')
            axs[3].legend()
            axs[3].grid(True)

            plt.tight_layout()
            plt.savefig("matlab_vs_cpp_trajectory_comparison_ALL.png", dpi=300, bbox_inches='tight')
            
            # plot trajectories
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
            plt.savefig("stateConstr_constraints_fullsolve_trajectory_ALL.png")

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
            plt.savefig("stateConstr_constraints_fullsolve_velocities_ALL.png")

            # CHANGED: plot u (no constraint lines for obstacles)
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
                ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
                ax.legend()

                
                
                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig("stateConst_constraints_fullsolve_u_ALL.png")

            norm_u_real = np.sum(U_actual * U_actual, axis=1)
            u_sq_real = self.dt * np.sum(norm_u_real)
            print("u^2 real when using a controller: ", u_sq_real)

            # post processing: obtain the inf norm
            x_right_sol = solution.y[:, -1].reshape(-1, 1)
            dif_bc = self.xf - x_right_sol
            dif_pos = self.xf[:self.N, 0] - x_right_sol[:self.N, 0]
            dif_vel = self.xf[self.N : , 0] - x_right_sol[self.N : , 0]

            inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
            inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
            inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

            print("Inf norm all: ", inf_norm_all)
            print("Inf norm pos: ", inf_norm_pos)
            print("Inf norm vel: ", inf_norm_vel)

if __name__ == "__main__":
    test = TestAghfDoublePendulumActivatedStateConstraint()
    test.setUp()
    test.test_run_ALM()