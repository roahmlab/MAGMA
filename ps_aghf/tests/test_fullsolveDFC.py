# fullsolve for dynamic feasibility constraints ALM
import unittest
from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import ipdb
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedCompositeALM  # Will need to extend
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import cleanup_folder


class TestAghfDoublePendulumDynamicFeasibility(unittest.TestCase):
    def setUp(self):
        self.run_name = "double-pendulum-swingup-ALM-fullsolve-dynamic-feasibility"
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        
        # Load dynamic feasibility data
        fp_data = os.path.join(base_dir, "tests/matlab_files/data_double_pendulum_DFC.mat")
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
        self.chebnodes = self.data["chebnodes"].reshape(-1).astype(dtype=np.double, order='F')
        self.D = self.data["D"].astype(dtype=np.double, order='F')
        self.D2 = self.data["D2"].astype(dtype=np.double, order='F')
        
        # Dynamic feasibility specific - no obstacles, no input/state constraints
        # Just k_cons for dynamic feasibility
        self.k_cons = self.data["k_cons_input"][0][0]  # Reusing this field
        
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
        self.folder_store =  "temp_store"

        print(f"Testing Dynamic Feasibility Constraints")
        print(f"k for DFC: {self.k}")
        

    def test_run_ALM_dynamic_feasibility(self):
        # Define only dynamic feasibility constraint, this test can and should be skipped imho
        constraint_list = [
            {
                "type": "DF",
                "k_cons": self.k
            }
        ]
        
        pset = ParameterSetActivatedCompositeALM(
            p=self.p, N=self.N, X0=self.X0, Xf=self.Xf, name=self.run_name, 
            s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, 
            method_name=self.method_name, max_steps=self.max_steps, ns_points=self.ns_points, 
            j_type=self.j_type, fp_urdf=self.fp_urdf,
            constraint_list=constraint_list
        )
        
        parameter_sets_ph2 = [pset] 
        base_storage = "/home/vansht/al_aghf/AGHF/ps_aghf/alm_tables/EXP3/FORWARDSIM_ACC"
        FN_FOLDER = f"rss_kinova_alm_timing_exp_FULLSOLVETEST"
        FP_FOLDER_STORE = os.path.join(base_storage, FN_FOLDER)
        cleanup_folder(FP_FOLDER_STORE)
        # Solve the AGHF (skip phase 1, only phase 2)
        experiment = Experiment(
            parameter_sets_ph2=parameter_sets_ph2,
            timeout=self.timeout,
            print_debug=self.print_debug, 
            folder_store=FP_FOLDER_STORE
        )
        
        result_states, result_multipliers = experiment.run_ALM_two_phase(
                                pset, 
                                pset_ph1=pset,  
                                mode="ALM", 
                                use_jacobian=False, 
                                skip_ph1=True,  # Set to True to skip Phase 1 if desired
                                force_ph2=True, # Set to True to force Phase 2 even if Phase 1 fails
                                return_separate_results=True,
                                phase1_only=False
                            )
        print(f"Finished solving in: {result_states.t_solve} seconds.")
        ipdb.set_trace()
        post_aghf = PostAghf(result_states)
        sol = result_states.sol
        ps_values = sol[-1, :]
        t_interp = np.linspace(-1, 1, int((2 / self.dt) + 1))
        chebnodes = pset.cheb_t

        # Post processing: compute u^2
        q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
        U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
        X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
        u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, self.dt)
        print("u^2 of the AGHF solution: ", u_sq_aghf)
        
        # Post processing: forward simulate the AGHF solution
        k_pos = 0
        k_vel = 0
        method_name_int = 'BDF'
        lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
        x0 = post_aghf.X0
        t_simul = [t_interp[0], t_interp[-1]]
        solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=method_name_int, t_eval=t_interp)
        U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))
        
        for ii in range(solution.y.shape[1]):
            U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)

        # Plot controls
        plt.figure(figsize=(10, 6))
        plt.plot(self.t, U_sol[:, 0], label='u1 (AGHF)')
        plt.plot(self.t, U_sol[:, 1], label='u2 (AGHF)')
        plt.xlabel('Time')
        plt.ylabel('Control')
        plt.legend()
        plt.grid(True)
        plt.tight_layout()
        plt.savefig("cpp_control_dynamic_feasibility.png", dpi=300, bbox_inches='tight')
        
        do_plot = True
        assert np.allclose(t_interp, self.t), "MATLAB and C++ time bases are mismatched!"
        
        # Compare trajectories
        ipdb.set_trace()
        matlab_traj = np.vstack((self.q1_t, self.q2_t, self.q1d_t, self.q2d_t)).T
        a = np.max(np.abs(X_aghf_t - matlab_traj))
        print(f"Max trajectory difference (C++ vs MATLAB): {a}\n")
        
        if do_plot:
            # C++ vs MATLAB Comparison
            fig, axs = plt.subplots(2, 2, figsize=(12, 10))
            
            # Plot q1
            axs[0, 0].plot(self.t, self.q1_t, 'b-', label='MATLAB q1', linewidth=2)
            axs[0, 0].plot(self.t, X_aghf_t[:, 0], 'r--', label='C++ q1', linewidth=2)
            axs[0, 0].set_xlabel('Time')
            axs[0, 0].set_ylabel('q1')
            axs[0, 0].set_title('Position q1 Comparison')
            axs[0, 0].legend()
            axs[0, 0].grid(True)

            # Plot q2
            axs[0, 1].plot(self.t, self.q2_t, 'b-', label='MATLAB q2', linewidth=2)
            axs[0, 1].plot(self.t, X_aghf_t[:, 1], 'r--', label='C++ q2', linewidth=2)
            axs[0, 1].set_xlabel('Time')
            axs[0, 1].set_ylabel('q2')
            axs[0, 1].set_title('Position q2 Comparison')
            axs[0, 1].legend()
            axs[0, 1].grid(True)

            # Plot q1_dot
            axs[1, 0].plot(self.t, self.q1d_t, 'b-', label='MATLAB q1_dot', linewidth=2)
            axs[1, 0].plot(self.t, X_aghf_t[:, 2], 'r--', label='C++ q1_dot', linewidth=2)
            axs[1, 0].set_xlabel('Time')
            axs[1, 0].set_ylabel('q1_dot')
            axs[1, 0].set_title('Velocity q1_dot Comparison')
            axs[1, 0].legend()
            axs[1, 0].grid(True)

            # Plot q2_dot
            axs[1, 1].plot(self.t, self.q2d_t, 'b-', label='MATLAB q2_dot', linewidth=2)
            axs[1, 1].plot(self.t, X_aghf_t[:, 3], 'r--', label='C++ q2_dot', linewidth=2)
            axs[1, 1].set_xlabel('Time')
            axs[1, 1].set_ylabel('q2_dot')
            axs[1, 1].set_title('Velocity q2_dot Comparison')
            axs[1, 1].legend()
            axs[1, 1].grid(True)

            plt.tight_layout()
            plt.savefig("matlab_vs_cpp_trajectory_dynamic_feasibility.png", dpi=300, bbox_inches='tight')
            
            # Plot integrated vs AGHF trajectory
            fig, axs = plt.subplots(2, 2, figsize=(12, 10))
            axs = axs.flatten()
            
            labels = ['q1', 'q2', 'q1_dot', 'q2_dot']
            for ii in range(4):
                ax = axs[ii]
                ax.plot(solution.t, solution.y[ii, :], 'b-', label=f'Integrated {labels[ii]}', linewidth=2)
                ax.plot(t_interp, X_aghf_t[:, ii], 'r--', label=f'AGHF {labels[ii]}', linewidth=2)
                ax.set_xlabel('Time')
                ax.set_ylabel(labels[ii])
                ax.set_title(f'{labels[ii]} Comparison')
                ax.legend()
                ax.grid(True)

            plt.tight_layout()
            plt.savefig("dynamic_feasibility_fullsolve_trajectory.png", dpi=300, bbox_inches='tight')

            # Plot controls
            fig, axs = plt.subplots(1, 2, figsize=(12, 5))
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, U_actual[:, ii], 'b-', label=f'u{ii+1}: Actual/real', linewidth=2)
                ax.plot(solution.t, U_sol[:, ii], 'r--', label=f'u{ii+1}: AGHF extracted', linewidth=2)
                ax.set_xlabel('Time')
                ax.set_ylabel(f'u{ii+1}')
                ax.set_title(f'Control u{ii+1}')
                ax.legend()
                ax.grid(True)
                
                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
                    
            plt.tight_layout()
            plt.savefig("dynamic_feasibility_fullsolve_u.png", dpi=300, bbox_inches='tight')

            norm_u_real = np.sum(U_actual * U_actual, axis=1)
            u_sq_real = self.dt * np.sum(norm_u_real)
            print("u^2 real when using a controller: ", u_sq_real)

            # Post processing: obtain the inf norm
            x_right_sol = solution.y[:, -1].reshape(-1, 1)
            dif_bc = self.xf - x_right_sol
            dif_pos = self.xf[:self.N, 0] - x_right_sol[:self.N, 0]
            dif_vel = self.xf[self.N:, 0] - x_right_sol[self.N:, 0]

            inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
            inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
            inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

            print("Inf norm all: ", inf_norm_all)
            print("Inf norm pos: ", inf_norm_pos)
            print("Inf norm vel: ", inf_norm_vel)

if __name__ == "__main__":
    test = TestAghfDoublePendulumDynamicFeasibility()
    test.setUp()
    test.test_run_ALM_dynamic_feasibility()