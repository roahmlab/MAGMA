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
import pandas as pd
import time

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
FOLDER_SCENARIOS = os.path.join(base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_from_aghf_soln_exp2/")
base_storage = "/home/vansht/al_aghf/AGHF/ps_aghf/alm_tables/exp2/ACC_FINAL_GRID_SEARCH"

# Parameters common to all runs
N = 7
BUFFER_RADIUS = 0.05
joint_spheres = [BUFFER_RADIUS] * N
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-ALM-exp2"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
TIMEOUT = 100  # 100s timeout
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

# ============================================================================
# FOCUSED GRID SEARCH - ONLY VARY k_cons_state FOR PHASE 1 AND PHASE 2
# ============================================================================

# Fixed parameters
K_VEC_1 = [1e5]
P_VEC = [7]
STOP_CRITERIA_VALUES = [2.5]
STOP_CRITERIA_TYPES = ["A"]

# FIXED Phase 1 parameters
C_CONS_PH1 = 250
K_CONS_OBS_PH1 = 1e6
K_CONS_INPUT_PH1 = 1.0

# FIXED Phase 2 parameters
C_CONS_PH2 = 250
K_CONS_OBS_PH2 = 1e6
K_CONS_INPUT_PH2 = 1.0

# GRID SEARCH - Only these two parameters
K_CONS_STATE_PH1_VEC = [1e3, 1e4, 1e5, 1e6, 1e7]
K_CONS_STATE_PH2_VEC = [1e3, 1e4, 1e5, 1e6, 1e7]

# Total combinations: 5 × 5 = 25
# With 10 scenarios: 25 × 10 = 250 runs
# At 30s average: ~2 hours
# At 100s max: ~7 hours

print(f"Grid search size: {len(K_CONS_STATE_PH1_VEC)} × {len(K_CONS_STATE_PH2_VEC)} = {len(K_CONS_STATE_PH1_VEC) * len(K_CONS_STATE_PH2_VEC)} combinations")
print(f"Total runs: {len(K_CONS_STATE_PH1_VEC) * len(K_CONS_STATE_PH2_VEC) * 10} (with 10 scenarios)")

# ============================================================================

# Scenarios
scenario_names = ['scenario_h_3_p7_from_aghf', 'scenario_e_5_p7_from_aghf', 
                  'scenario_e_8_p7_from_aghf', 'scenario_h_4_p7_from_aghf', 
                  'scenario_h_10_p7_from_aghf', 'scenario_e_7_p7_from_aghf', 
                  'scenario_h_7_p7_from_aghf', 'scenario_e_4_p7_from_aghf', 
                  'scenario_h_8_p7_from_aghf', 'scenario_e_3_p7_from_aghf']

# Position constraints
joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])
# Velocity constraints
velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

n_repeats = 1

# Create results tracking
grid_search_results = []

# Generate parameter combinations - ONLY varying k_cons_state
param_combinations = list(product(K_CONS_STATE_PH1_VEC, K_CONS_STATE_PH2_VEC))

print(f"\n{'='*80}")
print(f"Starting grid search over k_cons_state_ph1 and k_cons_state_ph2")
print(f"Total combinations: {len(param_combinations)}")
print(f"{'='*80}\n")

for combo_idx, (k_cons_state_ph1, k_cons_state_ph2) in enumerate(param_combinations):
    
    print(f"\n{'='*80}")
    print(f"Parameter combination {combo_idx + 1}/{len(param_combinations)}")
    print(f"k_cons_state_ph1={k_cons_state_ph1:.0e}, k_cons_state_ph2={k_cons_state_ph2:.0e}")
    print(f"{'='*80}\n")
    
    for ii in range(n_repeats):
        # Create unique folder name for this parameter combination
        FN_FOLDER = f"grid_search_state_ph1_{k_cons_state_ph1:.0e}_ph2_{k_cons_state_ph2:.0e}_repeat{ii}"
        
        FP_FOLDER_STORE = os.path.join(base_storage, FN_FOLDER)
        FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
        FP_FOLDER_OUTPUT = os.path.join(base_storage, FN_FOLDER_OUTPUT)
        FN_TABLE = "result_" + FN_FOLDER + ".csv"
        FN_ALL = "result_" + FN_FOLDER + "_all.csv"
        FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
        
        FP_FOLDER_INPUT = os.path.join(base_storage, FN_FOLDER)
        FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
        FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
        FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
        FP_FOLDER_PICKLES = FP_FOLDER_INPUT

        # Clean up folder
        cleanup_folder(FP_FOLDER_STORE)
        
        stop_criteria = {
            'value': STOP_CRITERIA_VALUES[0],
            'type': STOP_CRITERIA_TYPES[0],
        }
        
        for scenario_name in scenario_names:
            print(f"Processing scenario: {scenario_name}")
            
            fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
            data_scenario = loadmat(fp_scenario)
            
            q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
            q_start = q_traj[0, :].reshape(7, 1)
            q_end = q_traj[-1, :].reshape(7, 1)
            qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(7, 1)
            qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(7, 1)
            obs_mat = data_scenario['obs_mat_values'].T.astype(dtype=np.double, order='F')
            x_max = data_scenario['x_max'].astype(dtype=np.double, order='F').reshape(-1)
            u_max = data_scenario['u_max'].astype(dtype=np.double, order='F').reshape(-1)
            x_min = data_scenario['x_min'].astype(dtype=np.double, order='F').reshape(-1)
            u_min = data_scenario['u_min'].astype(dtype=np.double, order='F').reshape(-1)
            
            x0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F')
            xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F')
            
            # Define constraints for Phase 1 - ONLY k_cons_state_ph1 varies
            constraint_list_ph1 = [
                {
                    "type": "obstacles",
                    "obstacles_info": obs_mat,
                    "c_cons_obs": C_CONS_PH1,
                    "k_cons_obs": K_CONS_OBS_PH1
                },
                {
                    "type": "state",
                    "x_lower": x_min.reshape(-1, 1),
                    "x_upper": x_max.reshape(-1, 1),
                    "c_cons_state": C_CONS_PH1,
                    "k_cons_state": k_cons_state_ph1  # <-- GRID SEARCH PARAMETER
                },
                {
                    "type": "input",
                    "u_lower": u_min.reshape(-1, 1),
                    "u_upper": u_max.reshape(-1, 1),
                    "c_cons_input": C_CONS_PH1,
                    "k_cons_input": K_CONS_INPUT_PH1
                }
            ]
            
            # Define constraints for Phase 2 - ONLY k_cons_state_ph2 varies
            constraint_list_ph2 = [
                {
                    "type": "obstacles",
                    "obstacles_info": obs_mat,
                    "c_cons_obs": C_CONS_PH2,
                    "k_cons_obs": K_CONS_OBS_PH2
                },
                {
                    "type": "state",
                    "x_lower": x_min.reshape(-1, 1),
                    "x_upper": x_max.reshape(-1, 1),
                    "c_cons_state": C_CONS_PH2,
                    "k_cons_state": k_cons_state_ph2  # <-- GRID SEARCH PARAMETER
                },
                {
                    "type": "input",
                    "u_lower": u_min.reshape(-1, 1),
                    "u_upper": u_max.reshape(-1, 1),
                    "c_cons_input": C_CONS_PH2,
                    "k_cons_input": K_CONS_INPUT_PH2
                }
            ]
            
            for abs_tol in ABS_TOL_VEC:
                for rel_tol in REL_TOL_VEC:
                    for s_max in S_MAX_VEC_1:
                        for k_val in K_VEC_1:
                            for p_val in P_VEC:
                                
                                pset_ph2 = ParameterSetActivatedCompositeALM(
                                    p=p_val, N=N, X0=x0, Xf=xf, name=f"{RUN_NAME}_{scenario_name}", 
                                    s_max=s_max, k=k_val, abs_tol=abs_tol, rel_tol=rel_tol, 
                                    method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                    j_type=j_type, fp_urdf=fp_urdf,
                                    constraint_list=constraint_list_ph2
                                )
                                
                                pset_ph1 = ParameterSetActivatedCompositeALM(
                                    p=p_val, N=N, X0=x0, Xf=xf, name=f"{RUN_NAME}_{scenario_name}", 
                                    s_max=s_max, k=k_val, abs_tol=abs_tol, rel_tol=rel_tol, 
                                    method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                    j_type=j_type, fp_urdf=fp_urdf,
                                    constraint_list=constraint_list_ph1
                                )
                                
                                all_psets_ph2 = [pset_ph2]
                                
                                experiment = Experiment(
                                    parameter_sets_ph2=all_psets_ph2, 
                                    timeout=TIMEOUT, 
                                    print_debug=PRINT_DEBUG, 
                                    folder_store=FP_FOLDER_STORE,
                                    stop_criteria=stop_criteria
                                )
                                
                                start_time = time.time()
                                try:
                                    result_states, result_multipliers = experiment.run_ALM_two_phase(
                                        pset_ph2, 
                                        pset_ph1=pset_ph1,
                                        mode="ALM", 
                                        use_jacobian=False, 
                                        skip_ph1=False,
                                        force_ph2=True,
                                        return_separate_results=True,
                                        phase1_only=False
                                    )
                                    elapsed_time = time.time() - start_time
                                    success = True
                                    print(f"  ✓ Completed in {elapsed_time:.1f}s")
                                except Exception as e:
                                    print(f"  ✗ Error during optimization: {e}")
                                    elapsed_time = time.time() - start_time
                                    success = False
        
        # Post-processing
        print("Running post-processing...")
        pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
        _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
        print("Finished post-processing")
        
        N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
        pp_fwd = PostProcessingFwdSuccess(
            FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, 
            T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
            fp_folder_fwd_store=FP_FOLDER_FWD_STORE, 
            fp_folder_scenarios=FOLDER_SCENARIOS, 
            method_int=METHOD_INT
        )
        pp_fwd.run(MAX_WORKERS_FWD, debug=False)
        print("Finished forward simulating")
        
        # Load results and aggregate metrics
        try:
            results_df = pd.read_csv(FP_TABLE_OUTPUT)
            
            # Calculate aggregate metrics
            avg_inf_norm = results_df['inf_norm'].mean()
            max_inf_norm = results_df['inf_norm'].max()
            success_rate_inf_norm = (results_df['inf_norm'] < 0.05).mean()
            
            avg_real_u_sq = results_df['real_u_sq'].mean()
            
            # Check constraint satisfaction rates
            constraint_cols = ['post_fwd_sim_constraint_checker_obs', 
                             'post_fwd_sim_constraint_checker_state',
                             'post_fwd_sim_constraint_checker_input']
            
            if 'post_fwd_sim_constraint_checker_boxes' in results_df.columns:
                constraint_cols.append('post_fwd_sim_constraint_checker_boxes')
            
            constraint_satisfaction = {col: results_df[col].mean() for col in constraint_cols}
            all_constraints_satisfied = results_df[constraint_cols].all(axis=1).mean()
            
            grid_search_results.append({
                'k_cons_state_ph1': k_cons_state_ph1,
                'k_cons_state_ph2': k_cons_state_ph2,
                'avg_inf_norm': avg_inf_norm,
                'max_inf_norm': max_inf_norm,
                'success_rate_inf_norm': success_rate_inf_norm,
                'avg_real_u_sq': avg_real_u_sq,
                'all_constraints_satisfied_rate': all_constraints_satisfied,
                **constraint_satisfaction,
                'repeat': ii
            })
            
            print(f"\nResults for k_state_ph1={k_cons_state_ph1:.0e}, k_state_ph2={k_cons_state_ph2:.0e}:")
            print(f"  Avg inf_norm: {avg_inf_norm:.6f}")
            print(f"  Success rate (inf_norm < 0.05): {success_rate_inf_norm:.2%}")
            print(f"  Avg real_u_sq: {avg_real_u_sq:.4f}")
            print(f"  All constraints satisfied: {all_constraints_satisfied:.2%}")
            
        except Exception as e:
            print(f"Error loading results: {e}")

# Save grid search results
grid_results_df = pd.DataFrame(grid_search_results)
grid_results_path = os.path.join(base_storage, "grid_search_k_state_summary.csv")
grid_results_df.to_csv(grid_results_path, index=False)
print(f"\nGrid search summary saved to: {grid_results_path}")

# Print best configurations
print("\n" + "="*80)
print("BEST CONFIGURATIONS")
print("="*80)

if len(grid_results_df) > 0:
    # Best by success rate
    best_success = grid_results_df.loc[grid_results_df['success_rate_inf_norm'].idxmax()]
    print("\nBest by success rate (inf_norm < 0.05):")
    print(f"  k_cons_state_ph1={best_success['k_cons_state_ph1']:.0e}, k_cons_state_ph2={best_success['k_cons_state_ph2']:.0e}")
    print(f"  Success rate: {best_success['success_rate_inf_norm']:.2%}")
    
    # Best by avg inf_norm (among successful configs)
    successful_configs = grid_results_df[grid_results_df['success_rate_inf_norm'] > 0.5]
    if len(successful_configs) > 0:
        best_inf_norm = successful_configs.loc[successful_configs['avg_inf_norm'].idxmin()]
        print("\nBest by avg inf_norm (among configs with >50% success rate):")
        print(f"  k_cons_state_ph1={best_inf_norm['k_cons_state_ph1']:.0e}, k_cons_state_ph2={best_inf_norm['k_cons_state_ph2']:.0e}")
        print(f"  Avg inf_norm: {best_inf_norm['avg_inf_norm']:.6f}")
    
    # Best by constraint satisfaction
    best_constraints = grid_results_df.loc[grid_results_df['all_constraints_satisfied_rate'].idxmax()]
    print("\nBest by constraint satisfaction:")
    print(f"  k_cons_state_ph1={best_constraints['k_cons_state_ph1']:.0e}, k_cons_state_ph2={best_constraints['k_cons_state_ph2']:.0e}")
    print(f"  All constraints satisfied: {best_constraints['all_constraints_satisfied_rate']:.2%}")
    
    # Create a heatmap visualization
    import matplotlib.pyplot as plt
    pivot_success = grid_results_df.pivot(index='k_cons_state_ph1', columns='k_cons_state_ph2', values='success_rate_inf_norm')
    
    plt.figure(figsize=(10, 8))
    plt.imshow(pivot_success, cmap='RdYlGn', aspect='auto', origin='lower')
    plt.colorbar(label='Success Rate (inf_norm < 0.05)')
    plt.xlabel('k_cons_state_ph2')
    plt.ylabel('k_cons_state_ph1')
    plt.title('Grid Search: Success Rate Heatmap')
    
    # Set tick labels
    ph2_labels = [f'{x:.0e}' for x in sorted(grid_results_df['k_cons_state_ph2'].unique())]
    ph1_labels = [f'{x:.0e}' for x in sorted(grid_results_df['k_cons_state_ph1'].unique())]
    plt.xticks(range(len(ph2_labels)), ph2_labels, rotation=45)
    plt.yticks(range(len(ph1_labels)), ph1_labels)
    
    plt.tight_layout()
    plt.savefig(os.path.join(base_storage, 'grid_search_heatmap.png'), dpi=150)
    print(f"\nHeatmap saved to: {os.path.join(base_storage, 'grid_search_heatmap.png')}")

print("\n" + "="*80)
print("Grid search complete!")
print("="*80)