from scipy.io import loadmat,savemat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import ipdb
import pinocchio as pin
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedCompositeALM
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
import cProfile
import pstats
from pstats import SortKey
from itertools import product
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.utils import cleanup_folder
from ps_aghf.boxes import Boxes


def compute_consistency_metrics(ps_values, post_aghf, t_interp, model):
    """
    Compute kinematic and dynamic consistency metrics using Chebyshev differentiation.

    Args:
        ps_values: pseudo-spectral values
        post_aghf: PostAghf object (has encode, D, D2, get_cheb_coeffs, get_q_mat, N)
        t_interp: time points for evaluation
        model: pinocchio model

    Returns:
        r1: max ||Dq - v|| - kinematic velocity error (Dq from Chebyshev diff of q polynomial)
        r2: max ||Dv - a|| - kinematic acceleration error (Dv from Chebyshev diff of v polynomial)
        r_dyn: max ||ABA(q, v, RNEA(q, v, a)) - a|| - dynamic consistency residual
    """
    N = post_aghf.N
    n_timesteps = len(t_interp)

    # Get Xi at Chebyshev nodes and its derivatives via Chebyshev differentiation matrix
    Xi = post_aghf.encode(ps_values)  # (p+1, 2*N)
    dXi = np.dot(post_aghf.D, Xi)     # D @ Xi gives time derivative
    ddXi = np.dot(post_aghf.D2, Xi)   # D^2 @ Xi gives second time derivative

    # Evaluate at t_interp using Chebyshev interpolation
    q_mat = post_aghf.get_q_mat(t_interp)

    # Allocate arrays for evaluated quantities
    q_eval = np.zeros((n_timesteps, N))      # q(t)
    v_eval = np.zeros((n_timesteps, N))      # v(t) from state
    Dq_eval = np.zeros((n_timesteps, N))     # dq/dt from differentiating q polynomial
    Dv_eval = np.zeros((n_timesteps, N))     # dv/dt from differentiating v polynomial
    a_eval = np.zeros((n_timesteps, N))      # acceleration = d^2(q)/dt^2

    for ii in range(N):
        # Position q and its derivative Dq = d(q)/dt
        q_eval[:, ii] = q_mat @ post_aghf.get_cheb_coeffs(Xi[:, ii])
        Dq_eval[:, ii] = q_mat @ post_aghf.get_cheb_coeffs(dXi[:, ii])

        # Velocity v (from state) and its derivative Dv = d(v)/dt
        v_eval[:, ii] = q_mat @ post_aghf.get_cheb_coeffs(Xi[:, N + ii])
        Dv_eval[:, ii] = q_mat @ post_aghf.get_cheb_coeffs(dXi[:, N + ii])

        # Acceleration a = d^2(q)/dt^2
        a_eval[:, ii] = q_mat @ post_aghf.get_cheb_coeffs(ddXi[:, ii])

    # r1 = max ||Dq - v|| (kinematic velocity consistency)
    r1 = np.max(np.linalg.norm(Dq_eval - v_eval, axis=1))

    # r2 = max ||Dv - a|| (kinematic acceleration consistency)
    r2 = np.max(np.linalg.norm(Dv_eval - a_eval, axis=1))

    # r_dyn = max ||ABA(q, v, RNEA(q, v, a)) - a||
    data = model.createData()
    dyn_residuals = np.zeros(n_timesteps)

    for i in range(n_timesteps):
        q_i = q_eval[i, :]
        v_i = v_eval[i, :]
        a_i = a_eval[i, :]

        # tau = RNEA(q, v, a) - inverse dynamics
        tau = pin.rnea(model, data, q_i, v_i, a_i)

        # a_check = ABA(q, v, tau) - forward dynamics
        a_check = pin.aba(model, data, q_i, v_i, tau)

        # Residual
        dyn_residuals[i] = np.linalg.norm(a_check - a_i)

    r_dyn = np.max(dyn_residuals)

    return r1, r2, r_dyn


base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/sparrows_scenarios")


# base_storage = "/home/vansht/al_aghf/AGHF/ps_aghf/alm_tables/insanity/exp3"
base_storage = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "alm_tables/TEST/exp3")

# Parameters common to all runsd
N = 7
BUFFER_RADIUS = 0.05 #default is 0.05, you can use 0.1 as well, which may be a bit risky for the action functional, but gets good obstacle clearance regardless
joint_spheres = [BUFFER_RADIUS] * N
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-ALM"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
TIMEOUT = 60 # time in seconds
MAX_WORKERS_SOLVE = 1
MAX_WORKERS_FWD = 20
fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
j_type = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')
TIME_SCALING_FACTOR_VEC = [1.0]
# For forward simulation
DT = 1e-2
THS = [0.05]
T_TOTAL = 2.0
K_P_VEC = [100]
K_V_VEC = [100]
K_CONTROLLER_LIST = list(product(K_P_VEC, K_V_VEC))
METHOD_INT = "BDF"

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]

S_MAX_VEC_1 = [500]
K_VEC_1 = [1e5] #default was 1e4
k = 1e5
P_VEC = [7]

# ALM constraint parameters
# c_cons = 200
# k_cons_obs = 1e5
# k_cons_state = 1e4
# k_cons_input = 1e2 #def is 1e3
# k_cons_box = 1e4 #default is 1e4

c_cons_ph1 = 250
c_cons = 200
k_cons_obs_ph1 = 1e6
k_cons_state_ph1 = 1e4
k_cons_input_ph1 = 1e2

c_cons_ph2 = 250
k_cons_obs = 1e5
k_cons_state = 1e4
k_cons_input = 1e2 #def is 1e3
k_cons_box = 1e6 #default is 1e4



STOPPING_CRITERIA = "A"
stop_criteria = {
    'value': 2.5,
    'type': "A",
}
# indices = [2, 3, 4, 5, 16, 17, 18, 19, 20, 21]
# kinova_blender_sparrows_scene_002
# kinova_blender_sparrows_scene_004
# kinova_blender_sparrows_scene_016
#  kinova_blender_sparrows_scene_017
# kinova_blender_sparrows_scene_018
# kinova_blender_sparrows_scene_019
# kinova_blender_sparrows_scene_020
# kinova_blender_sparrows_scene_021
indices = [2,4,16,17,18,19,20,21]
#indices = [4, 19, 20, 21]
#indices = [2,16,17,18,19,20,21]
#indices = [4]
#indices = [20]
#indices = [5,17,21,2,19,5]
#indices = [19]
n_repeats = 1
#indices = [4]

# Position constraints
joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])
# Velocity constraints
velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])
# State constraints
x_min = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_max = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
# Input constraints
u_min = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F') 
u_max = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')
data_dir = os.path.join(os.path.dirname(__file__), 'data')
os.makedirs(data_dir, exist_ok=True)
for ii in range(n_repeats):
    # ########################################################################
    FN_FOLDER = f"rss_kinova_alm_timing_exp_repeat={ii}"
    # ########################################################################
    
    FP_FOLDER_STORE = os.path.join(base_storage, FN_FOLDER)

    FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
    FP_FOLDER_OUTPUT = os.path.join(base_storage, FN_FOLDER_OUTPUT)
    FN_TABLE = "result_" + FN_FOLDER + ".csv"
    FN_ALL = "result_" + FN_FOLDER + "_all.csv"
    FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
    # for post processing
    FP_FOLDER_INPUT = os.path.join(base_storage, FN_FOLDER)

    FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
    FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
    FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
    FP_FOLDER_PICKLES = FP_FOLDER_INPUT

    # Clean up folder
    cleanup_folder(FP_FOLDER_STORE)
    all_psets_ph2 = []
    
    for index in indices:
        scenario_name = f"scene_{str(index).zfill(3)}"
        
        fp_scene = os.path.join(folder_scenarios, f'scene_{str(index).zfill(3)}.csv')
        
        boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)
        obs_mat_values_spheres = boxes.get_sphere_over_approximation().astype(dtype=np.double, order='F')
        q_start = boxes.q_start.reshape(7)
        q_end = boxes.q_goal.reshape(7)
        qd_start = boxes.q_start * 0.0
        qd_end = boxes.q_start * 0.0
        X0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F').reshape(-1, 1)
        Xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F').reshape(-1, 1)
        
        # Define constraints for ALM approach
        constraint_list_ph1 = [
            {
                "type": "obstacles",
                "obstacles_info": obs_mat_values_spheres,
                "c_cons_obs": c_cons_ph1,
                "k_cons_obs": k_cons_obs_ph1
            },
            {
                "type": "state",
                "x_lower": x_min.reshape(-1, 1),
                "x_upper": x_max.reshape(-1, 1),
                "c_cons_state": c_cons_ph1,
                "k_cons_state": k_cons_state_ph1
            },
            {
                "type": "input",
                "u_lower": u_min.reshape(-1, 1),
                "u_upper": u_max.reshape(-1, 1),
                "c_cons_input": c_cons_ph1,
                "k_cons_input": k_cons_input_ph1
            },
            #  {
            #      "type": "DF",
            #      "k_cons": k
            # },
            # {
            #     "type": "boxes",
            #     "boxes_data": boxes,
            #     "joint_radii": joint_spheres,
            #     "c_cons_boxes": c_cons,
            #     "k_cons_boxes": k_cons_box
            # }
        ]
        
        constraint_list = [
            # {
            #     "type": "obstacles",
            #     "obstacles_info": obs_mat_values_spheres,
            #     "c_cons_obs": c_cons,
            #     "k_cons_obs": k_cons_obs
            # },
            {
                "type": "state",
                "x_lower": x_min.reshape(-1, 1),
                "x_upper": x_max.reshape(-1, 1),
                "c_cons_state": c_cons_ph2,
                "k_cons_state": k_cons_state
            },
            {
                "type": "input",
                "u_lower": u_min.reshape(-1, 1),
                "u_upper": u_max.reshape(-1, 1),
                "c_cons_input": c_cons_ph2,
                "k_cons_input": k_cons_input
            },
            {
                "type": "boxes",
                "boxes_data": boxes,
                "joint_radii": joint_spheres,
                "c_cons_boxes": c_cons_ph2,
                "k_cons_boxes": k_cons_box
            },
            #  {
            #      "type": "DF",
            #      "k_cons": k
            # }
        ]


        # pset = ParameterSetActivatedCompositeALM(
        #     p=P_VEC, N=N, X0=X0, Xf=Xf, name=f"{RUN_NAME}_{scenario_name}", 
        #     s_max=S_MAX_VEC_1, k=K_VEC_1, abs_tol=ABS_TOL_VEC, rel_tol=REL_TOL_VEC, 
        #     method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
        #     j_type=j_type, fp_urdf=fp_urdf,
        #     constraint_list=constraint_list
        # )
        
        
        for p in P_VEC:
            for s_max in S_MAX_VEC_1:
                for k in K_VEC_1:
                    for abs_tol in ABS_TOL_VEC:
                        for rel_tol in REL_TOL_VEC:
                            
                            pset = ParameterSetActivatedCompositeALM(
                                p=p, N=N, X0=X0, Xf=Xf, name=f"{RUN_NAME}_{scenario_name}", 
                                s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                j_type=j_type, fp_urdf=fp_urdf,
                                constraint_list=constraint_list
                            )
                            pset_ph1 = ParameterSetActivatedCompositeALM(
                                p=p, N=N, X0=X0, Xf=Xf, name=f"{RUN_NAME}_{scenario_name}", 
                                s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                j_type=j_type, fp_urdf=fp_urdf,
                                constraint_list=constraint_list_ph1
                            )
                            #pset_ph1 = [pset_ph1]
                            all_psets_ph2 = [pset]
                            
                            experiment = Experiment(parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, 
                                print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE,stop_criteria = stop_criteria)
                            
                            result_states, result_multipliers = experiment.run_ALM_two_phase(
                                pset, 
                                pset_ph1=pset_ph1,  
                                mode="ALM", 
                                use_jacobian=False, 
                                skip_ph1=False,  # Set to True to skip Phase 1 if desired
                                force_ph2=True, # Set to True to force Phase 2 even if Phase 1 fails
                                return_separate_results=True,
                                phase1_only=False
                            )
                            post_aghf = PostAghf(result_states)

                            sol = result_states.sol
                            ps_values_ini = sol[0,:]
                            ps_values = sol[-1, :]
                            t_interp = np.linspace(-1, 1, int((2 / DT) + 1) )
                            chebnodes = pset.cheb_t

                            # # post processing: compute u^2
                            n_states = 2 * (p-1) * N
                            q_traj_ini_guess,_,_ = post_aghf.get_q_qd_qdd(result_states.pset.init_ps_values[:n_states], t_interp)
                            q_traj_fwd, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
                            U_sol = post_aghf.compute_u_matrix(q_traj_fwd, qd, qdd)
                            X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
                            u_sq_aghf, _ = post_aghf.compute_u_sq(q_traj_fwd, qd, qdd, DT)
                            print("u^2 of the AGHF solution: ", u_sq_aghf)
                            
                            
                            
                            
                            # post processing: forward simulate for storing stuff for the blender visualization
                            k_pos = 0
                            k_vel = 0
                            method_name_int = 'BDF'
                            lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
                            x0 = post_aghf.X0
                            t_simul = [t_interp[0], t_interp[-1]]
                            solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=method_name_int, t_eval=t_interp,max_step = DT,rtol=1e-10, atol=1e-12)
                            U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))
                            
                            for ii in range(solution.y.shape[1]):
                                U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)


                            mat_data = {
                            'q_traj_fwd': q_traj_fwd.T,
                            'scenario_name': scenario_name,
                            'q_traj_ini_guess': q_traj_ini_guess,
                            'solution_t': solution.t.reshape(1, -1),
                            'X_spec_t': X_aghf_t,
                            'solution_y': solution.y,
                            'U_actual': U_actual,
                            'U_sol': U_sol
                            }


                        
                            mat_filename = os.path.join(data_dir, f'{scenario_name}_results_ALM.mat')
                            savemat(mat_filename, mat_data)
                            print(f"Data saved to {mat_filename}")
                                
                     
    
    # all_psets_ph2 = [pset]
    # experiment = Experiment(parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, 
    #     print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE)
    # result_states, result_multipliers = experiment.run_ALM_two_phase(
    #     pset, 
    #     pset_ph1=None,  # Will use copy of pset
    #     mode="ALM", 
    #     use_jacobian=False, 
    #     skip_ph1=False,  # Set to True to skip Phase 1 if desired
    #     force_ph2=True, # Set to True to force Phase 2 even if Phase 1 fails
    #     return_separate_results=True,
    #     phase1_only=False
    # )
    
    
    # experiment = Experiment(parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, 
    #                       print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE)
    
    # #Run ALM optimization for each parameter set
    # # for pset in all_psets_ph2:
    # #     result_states, result_multipliers = experiment.run_ALM(pset, mode="ALM", 
    # #                                                          use_jacobian=False, 
    # #                                                          return_separate_results=True)
        
    # for pset in all_psets_ph2:
    #     result_states, result_multipliers = experiment.run_ALM_two_phase(
    #         pset, 
    #         pset_ph1=None,  # Will use copy of pset
    #         mode="ALM", 
    #         use_jacobian=False, 
    #         skip_ph1=False,  # Set to True to skip Phase 1 if desired
    #         force_ph2=True, # Set to True to force Phase 2 even if Phase 1 fails
    #         return_separate_results=True,
    #         phase1_only=False
    #     )
    
    #
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")


    N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=folder_scenarios, method_int=METHOD_INT) 
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating") 
    
    POST_AGHF = False
    if POST_AGHF == True:
        post_aghf = PostAghf(result_states)
        sol = result_states.sol
        
        ps_values_ini = sol[0,:]
        #ps_values = pset.generate_ps_traj_line()
        ps_values = sol[-1, :]
        #ps_values = ps_values_ini
        t_interp = np.linspace(-1, 1, int((2 / DT) + 1) )
        chebnodes = pset.cheb_t

        # # post processing: compute u^2
        n_states = 2 * (p-1) * N
        q_traj_ini_guess, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(result_states.pset.init_ps_values[:n_states], t_interp)
        q_traj_fwd, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
        ## Check 
        q = q_traj_fwd  # (201, 7)
        dt = DT
        N, n_states = q.shape

        # --- First derivative: qd_fd (velocity) ---
        qd_fd = np.zeros_like(q)

        # central difference for interior points
        qd_fd[1:-1] = (q[2:] - q[:-2]) / (2.0 * dt)

        # forward / backward difference at boundaries
        qd_fd[0]  = (q[1]  - q[0])  / dt
        qd_fd[-1] = (q[-1] - q[-2]) / dt

        # --- Second derivative: qdd_fd (acceleration) ---
        qdd_fd = np.zeros_like(q)

        # central 2nd-order difference for interior points
        qdd_fd[1:-1] = (q[2:] - 2.0 * q[1:-1] + q[:-2]) / (dt**2)

        # simple one-sided stencils at boundaries
        qdd_fd[0]  = (q[2]   - 2.0 * q[1]   + q[0])    / (dt**2)
        qdd_fd[-1] = (q[-1]  - 2.0 * q[-2]  + q[-3])   / (dt**2)

        # --- Compare with outputs from get_q_qd_qdd ---
        # qd, qdd are what you already got from post_aghf.get_q_qd_qdd(...)
        qd_err_max   = np.max(np.abs(qd_fd  - qd))
        qdd_err_max  = np.max(np.abs(qdd_fd - qdd))

        qd_err_per_state  = np.max(np.abs(qd_fd  - qd),  axis=0)  # shape (7,)
        qdd_err_per_state = np.max(np.abs(qdd_fd - qdd), axis=0)  # shape (7,)
        qd_diff_interior  = qd_fd[1:-1]  - qd[1:-1]
        qdd_diff_interior = qdd_fd[1:-1] - qdd[1:-1]


        for i in range(n_states):
            fig, axs = plt.subplots(2, 1, sharex=True, figsize=(8, 6))

            # ----- qd comparison -----
            axs[0].plot(t_interp, qd[:, i], label='qd (basic)')
            axs[0].plot(t_interp, qd_fd[:, i], linestyle='--', label='qd (fd)')
            axs[0].set_ylabel(f'qd state {i}')
            axs[0].legend()
            axs[0].grid(True, alpha=0.3)

            
            # if you don't want error overlaid, comment out twin axis and use second subplot instead

            # ----- qdd comparison -----
            axs[1].plot(t_interp, qdd[:, i], label='qdd (basic)')
            axs[1].plot(t_interp, qdd_fd[:, i], linestyle='--', label='qdd (fd)')
            axs[1].set_xlabel('time [s]')
            axs[1].set_ylabel(f'qdd state {i}')
            axs[1].legend()
            axs[1].grid(True, alpha=0.3)

            

            fig.suptitle(f'qd & qdd: get_q_qd_qdd vs finite diff, state {i}')
            fig.tight_layout()

            # Save figure
            fname = f'qd_qdd_compare_state_{i}.png'
            fig.savefig(fname, dpi=300)
            plt.close(fig)

            print(f"Saved {fname}")
        print("Interior max |qd_fd - qd|:",  np.max(np.abs(qd_diff_interior)))
        print("Interior max |qdd_fd - qdd|:", np.max(np.abs(qdd_diff_interior)))

        print("Max |qd_fd - qd| over all time & states:", qd_err_max)
        print("Max |qdd_fd - qdd| over all time & states:", qdd_err_max)
        print("Per-state max |qd_fd - qd|:", qd_err_per_state)
        print("Per-state max |qdd_fd - qdd|:", qdd_err_per_state)
        

        # qd = qd_fd
        # qdd = qdd_fd
        U_sol = post_aghf.compute_u_matrix(q_traj_fwd, qd, qdd)
        X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
        u_sq_aghf, _ = post_aghf.compute_u_sq(q_traj_fwd, qd, qdd, DT)
        print("u^2 of the AGHF solution: ", u_sq_aghf)

        # Compute consistency metrics for initial guess
        print("\n=== Consistency Metrics for INITIAL GUESS ===")
        r1_ini, r2_ini, r_dyn_ini = compute_consistency_metrics(
            ps_values_ini, post_aghf, t_interp, post_aghf.model
        )
        print(f"r1 (max ||Dq - v||):                          {r1_ini:.6e}")
        print(f"r2 (max ||Dv - a||):                          {r2_ini:.6e}")
        print(f"r_dyn (max ||ABA(q,v,RNEA(q,v,a)) - a||):     {r_dyn_ini:.6e}")

        # Compute consistency metrics for final solution
        print("\n=== Consistency Metrics for FINAL SOLUTION ===")
        r1_final, r2_final, r_dyn_final = compute_consistency_metrics(
            ps_values, post_aghf, t_interp, post_aghf.model
        )
        print(f"r1 (max ||Dq - v||):                          {r1_final:.6e}")
        print(f"r2 (max ||Dv - a||):                          {r2_final:.6e}")
        print(f"r_dyn (max ||ABA(q,v,RNEA(q,v,a)) - a||):     {r_dyn_final:.6e}")
        print()
        
        # post processing: forward simulate the AGHF solution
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
        

        # Save data to .mat file
        data_dir = os.path.join(os.path.dirname(__file__), 'data')
        os.makedirs(data_dir, exist_ok=True)
        
        mat_data = {
            'q_traj_fwd': q_traj_fwd.T,
            'scenario_name': scenario_name,
            'q_traj_ini_guess': q_traj_ini_guess,
            'solution_t': solution.t.reshape(1, -1),
            'X_spec_t': X_aghf_t,
            'solution_y': solution.y,
            'U_actual': U_actual,
            'U_sol': U_sol
        }
        
        mat_filename = os.path.join(data_dir, f'{scenario_name}_results_ALM.mat')
        savemat(mat_filename, mat_data)
        print(f"Data saved to {mat_filename}")
        do_plot = True

        if do_plot:
            # plot trajectories
            num_cols = 4
            num_rows = math.ceil(post_aghf.N / num_cols)
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
                ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
                ax.legend()
            # breakpoint()
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)

            plt.tight_layout()
            plt.savefig("ALM_kinova_trajectory_h.png")

            # plot velocities
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                idx = ii + post_aghf.N
                ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
                ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
                ax.axhline(y=velocity_limit_lower[ii], color='red', linestyle='--', alpha=0.7, label='Lower limit')
                ax.axhline(y=velocity_limit_upper[ii], color='red', linestyle='--', alpha=0.7, label='Upper limit')
                ax.legend()
                ax.set_title(f'Joint {ii+1} Velocity')
                ax.set_xlabel('Time')
                ax.set_ylabel('Velocity (rad/s)')
                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig("alm_kinova_velocities.png")

            # CHANGED: plot u 
            fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
            axs = axs.flatten()
            for ii in range(post_aghf.N):
                ax = axs[ii]
                ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
                ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
                ax.axhline(y=u_min[ii], color='red', linestyle='--', alpha=0.7, label='Lower torque limit')
                ax.axhline(y=u_max[ii], color='red', linestyle='--', alpha=0.7, label='Upper torque limit')
                ax.legend()
                ax.set_title(f'Joint {ii+1} Torque')
                ax.set_xlabel('Time')
                ax.set_ylabel('Torque (Nm)')

                
                
                for node in chebnodes:
                    ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
            for ax in axs[post_aghf.N:]:
                fig.delaxes(ax)
            plt.tight_layout()
            plt.savefig("alm_kinova_torque.png")

            norm_u_real = np.sum(U_actual * U_actual, axis=1)
            u_sq_real = DT * np.sum(norm_u_real)
            print("u^2 real when using a controller: ", u_sq_real)

            x_right_sol = solution.y[:, -1].reshape(-1, 1)
            dif_bc = Xf - x_right_sol
            dif_pos = Xf[:post_aghf.N, 0] - x_right_sol[:post_aghf.N, 0]
            dif_vel = Xf[post_aghf.N:, 0] - x_right_sol[post_aghf.N:, 0]

            inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
            inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
            inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

            print("Inf norm all: ", inf_norm_all)
            print("Inf norm pos: ", inf_norm_pos)
            print("Inf norm vel: ", inf_norm_vel)


    # plt.figure(figsize=(10, 6))
    # plt.plot(t_interp, U_sol[:, 0], label='Column 0')
    # plt.plot(t_interp, U_sol[:, 1], label='Column 1')
    # plt.xlabel('Time')
    # plt.ylabel('U_sol')
    # plt.legend()
    # plt.grid(True)
    # plt.tight_layout()
    # plt.savefig("control_KinovaALM", dpi=300, bbox_inches='tight')
    
    
    # pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    
    # _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    # print("finished postprocessing")
    
    # N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
    # pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, 
    #                                 T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
    #                                 fp_folder_fwd_store=FP_FOLDER_FWD_STORE, 
    #                                 fp_folder_scenarios=folder_scenarios, method_int=METHOD_INT)
    # pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    # print("finished forward simulating")