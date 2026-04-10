from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import ipdb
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

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
#FOLDER_SCENARIOS = os.path.join(base_dir, "AGHF_comparisons/sparrows_scenarios")
FOLDER_SCENARIOS = os.path.join( base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_from_aghf_soln_exp2/")
#base_storage = "/home/vansht/al_aghf/AGHF/ps_aghf/fresh_alm_tables/AHHHH"
# base_storage = "/home/vansht/al_aghf/AGHF/ps_aghf/alm_tables/insanity/exp2"
base_storage = os.path.join(base_dir, "ps_aghf/alm_tables/TEST/exp2_dump")

# Parameters common to all runs
N = 7
BUFFER_RADIUS = 0.00
joint_spheres = [BUFFER_RADIUS] * N
PRINT_DEBUG = False 
NS_POINTS = int(1e2)
RUN_NAME = "kinova-ALM-exp2"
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
STOPPING_CRITERIA = "u_sq"
S_MAX_VEC_1 = [500]
K_VEC_1 = [1e5] #defualt is 1e4, 1e3 comes from BLAZE, used >1e5 before to get inf_norm to be good
P_VEC = [7] #7 works too, 4 is faster and still gets good results
stop_criteria = {
    'value': 2.5,
    'type': "A",
}
# ALM constraint parameters
# c_cons_ph2 = 200
# k_cons_obs_ph2 = 1e4
# k_cons_state_ph2 = 1e4
# k_cons_input_ph2 = 1e3
# k_cons_box = 1e4

# c_cons_ph1 = 250
# k_cons_obs_ph1 = 2e5
# k_cons_state_ph1 = 1e8
# k_cons_input_ph1 = 1.0

# c_cons_ph2 = 250.0
# k_cons_obs_ph2 = 1e1
# k_cons_state_ph2 = 1e2
# k_cons_input_ph2 = 1.0
# k_cons_box_ph2 = None  # Not used in exp 2

# c_cons_ph1 = 250
# #c_cons = 200
# k_cons_obs_ph1 = 1e6
# k_cons_state_ph1 = 1e5
# k_cons_input_ph1 = 1

# c_cons_ph2 = 250
# k_cons_obs = 1e5
# k_cons_state_ph2 = 1e5
# k_cons_input_ph2 = 1 #def is 1e3
# k_cons_obs_ph2 = 1e6 #default is 1e4

#--ckpt, one set of params that work
# c_cons_ph1 = 250
# k_cons_obs_ph1 = 1e3
# k_cons_state_ph1 = 1e4
# k_cons_input_ph1 = 1.0

# c_cons_ph2 = 250
# k_cons_obs_ph2 = 1e3
# k_cons_state_ph2 = 1e4
# k_cons_input_ph2 = 1.0

#fast but with annoying ass residuals in obs
# c_cons_ph1 = 100
# k_cons_obs_ph1 = 2e5
# k_cons_state_ph1 = 1e3
# k_cons_input_ph1 = 1.0

# c_cons_ph2 = 100
# k_cons_obs_ph2 = 2e5
# k_cons_state_ph2 = 1e3
# k_cons_input_ph2 = 1.0


c_cons_ph1 = 200  
k_cons_obs_ph1 = 1e2    
k_cons_state_ph1 = 1e4   
k_cons_input_ph1 = 1

c_cons_ph2 = 200
k_cons_obs_ph2 = 1e3
k_cons_state_ph2 = 1e4
k_cons_input_ph2 = 1.0
# c_cons_ph1 = 250.0
# k_cons_obs_ph1 = 2e5
# k_cons_state_ph1 = 1e8
# k_cons_input_ph1 = 1.0

# c_cons_ph2 = 250
# k_cons_obs_ph2 = 1e4
# k_cons_state_ph2 = 1e2
# k_cons_input_ph2 = 1.0
# k_cons_box_ph2 = None


# c_cons_ph1 = 250
# k_cons_obs_ph1 = 1e4
# k_cons_state_ph1 = 1e8
# k_cons_input_ph1 = 1.0

# c_cons_ph2 = 250
# k_cons_obs_ph2 = 1e2
# k_cons_state_ph2 = 1e7
# k_cons_input_ph2 = 1.0
# k_cons_box_ph2 = None  # Not used in exp 2

indices = [2, 3, 4, 5, 16, 17, 18, 19, 20, 21]
#indices = [2]
n_repeats = 1
#scenario_names = [sc[:-4] for sc in os.listdir(FOLDER_SCENARIOS)]
# missing_scenarios = [
#     'scenario_e_1_p7_from_aghf',
#     'scenario_e_2_p7_from_aghf', 
#     'scenario_e_6_p7_from_aghf',
#     'scenario_e_8_p7_from_aghf',
#     'scenario_e_9_p7_from_aghf',
#     'scenario_e_10_p7_from_aghf',
#     'scenario_h_2_p7_from_aghf',
#     'scenario_h_3_p7_from_aghf',
#     'scenario_h_4_p7_from_aghf',
#     'scenario_h_5_p7_from_aghf',
#     'scenario_h_6_p7_from_aghf',
#     'scenario_h_7_p7_from_aghf',
#     'scenario_h_8_p7_from_aghf',
#     'scenario_h_9_p7_from_aghf',
#     'scenario_h_10_p7_from_aghf'
# ]
scenario_names = ['scenario_h_3_p7_from_aghf', 'scenario_e_5_p7_from_aghf', 
                  'scenario_e_8_p7_from_aghf', 'scenario_h_4_p7_from_aghf', 
                  'scenario_h_10_p7_from_aghf', 'scenario_e_7_p7_from_aghf', 
                  'scenario_h_7_p7_from_aghf', 'scenario_e_4_p7_from_aghf', 
                  'scenario_h_8_p7_from_aghf', 'scenario_e_3_p7_from_aghf']

#scenario_names = ['scenario_e_5_p7_from_aghf']

#scenario_names = ['scenario_h_3_p7_from_aghf']
#scenario_names = ['scenario_e_5_p7_from_aghf']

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
    
    for scenario_name in scenario_names:
        fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
        # fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
        # j_type = N_to_j_type[N]
        data_scenario = loadmat(fp_scenario)
        
        q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
        q_start = q_traj[0, :].reshape(7, 1)
        q_end = q_traj[-1, :].reshape(7, 1)
        qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(7, 1)
        qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(7, 1)
        # obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').reshape(-1)
        #ipdb.set_trace()
        obs_mat = data_scenario['obs_mat_values'].T.astype(dtype=np.double, order='F')
        x_max = data_scenario['x_max'].astype(dtype=np.double, order='F').reshape(-1)
        u_max = data_scenario['u_max'].astype(dtype=np.double, order='F').reshape(-1)
        x_min = data_scenario['x_min'].astype(dtype=np.double, order='F').reshape(-1)
        u_min = data_scenario['u_min'].astype(dtype=np.double, order='F').reshape(-1)
        
        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
        
        # Define constraints for ALM approach
        
        constraint_list_ph1 = [
            {
                "type": "obstacles",
                "obstacles_info": obs_mat,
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
            }
            # {
            #     "type": "boxes",
            #     "boxes_data": boxes,
            #     "joint_radii": joint_spheres,
            #     "c_cons_boxes": c_cons,
            #     "k_cons_boxes": k_cons_box
            # }
        ]
        constraint_list = [
            {
                "type": "obstacles",
                "obstacles_info": obs_mat,
                "c_cons_obs": c_cons_ph2,
                "k_cons_obs": k_cons_obs_ph2
            },
            {
                "type": "state",
                "x_lower": x_min.reshape(-1, 1),
                "x_upper": x_max.reshape(-1, 1),
                "c_cons_state": c_cons_ph2,
                "k_cons_state": k_cons_state_ph2
            },
            {
                "type": "input",
                "u_lower": u_min.reshape(-1, 1),
                "u_upper": u_max.reshape(-1, 1),
                "c_cons_input": c_cons_ph2,
                "k_cons_input": k_cons_input_ph2
            }
            # {
            #     "type": "boxes",
            #     "boxes_data": boxes,
            #     "joint_radii": joint_spheres,
            #     "c_cons_boxes": c_cons,
            #     "k_cons_boxes": k_cons_box
            # }
        ]


        # pset = ParameterSetActivatedCompositeALM(
        #     p=P_VEC, N=N, X0=X0, Xf=Xf, name=f"{RUN_NAME}_{scenario_name}", 
        #     s_max=S_MAX_VEC_1, k=K_VEC_1, abs_tol=ABS_TOL_VEC, rel_tol=REL_TOL_VEC, 
        #     method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
        #     j_type=j_type, fp_urdf=fp_urdf,
        #     constraint_list=constraint_list
        # )
        all_psets_ph2 = []
        
        for p in P_VEC:
            for s_max in S_MAX_VEC_1:
                for k in K_VEC_1:
                    for abs_tol in ABS_TOL_VEC:
                        for rel_tol in REL_TOL_VEC:
                            
                            pset = ParameterSetActivatedCompositeALM(
                                p=p, N=N, X0=x0, Xf=xf, name=f"{RUN_NAME}_{scenario_name}", 
                                s_max=500, k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                j_type=j_type, fp_urdf=fp_urdf,
                                constraint_list=constraint_list,use_interpolation=False,
                            )
                            all_psets_ph2 = [pset]
                            pset_ph1 = ParameterSetActivatedCompositeALM(
                                p=p, N=N, X0=x0, Xf=xf, name=f"{RUN_NAME}_{scenario_name}", 
                                s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                j_type=j_type, fp_urdf=fp_urdf,
                                constraint_list=constraint_list_ph1,use_interpolation=False,
                            )
                            print("SCENARIO_NAME:",scenario_name)
                            #ipdb.set_trace()
                            experiment = Experiment(parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, 
                                print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE,stop_criteria = stop_criteria)
                            result_states, result_multipliers = experiment.run_ALM_two_phase(
                                pset, 
                                pset_ph1=pset_ph1,  # Will use copy of pset
                                mode="ALM", 
                                use_jacobian=False, 
                                skip_ph1=False,  # Set to True to skip Phase 1 if desired
                                force_ph2=True, # Set to True to force Phase 2 even if Phase 1 fails
                                return_separate_results=True,
                                phase1_only=False
                            )
                
                            
    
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
    

    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")


    N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating") 
    
    POST_AGHF = False
    if POST_AGHF == True:
        post_aghf = PostAghf(result_states)
        sol = result_states.sol
        ps_values = sol[-1, :]
        t_interp = np.linspace(-1, 1, int((2 / DT) + 1) )
        chebnodes = pset.cheb_t

        # # post processing: compute u^2
        q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
        U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
        X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
        u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, DT)
        print("u^2 of the AGHF solution: ", u_sq_aghf)
        
        
        
        do_POSTAGHF = False
        if do_POSTAGHF:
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

            do_plot = False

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

                for ax in axs[post_aghf.N:]:
                    fig.delaxes(ax)

                plt.tight_layout()
                plt.savefig("ALM_kinova_trajectory.png")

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
                dif_bc = xf - x_right_sol
                dif_pos = xf[:post_aghf.N, 0] - x_right_sol[:post_aghf.N, 0]
                dif_vel = xf[post_aghf.N:, 0] - x_right_sol[post_aghf.N:, 0]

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