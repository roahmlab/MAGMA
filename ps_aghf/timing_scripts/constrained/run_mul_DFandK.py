from scipy.io import loadmat, savemat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import pandas as pd
from datetime import datetime
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedCompositeALM
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate, get_u_curr
from ps_aghf.post_processing import PostProcessing
from ps_aghf.utils import cleanup_folder
from ps_aghf.boxes import Boxes

# =============================================================================
# EXPERIMENT CONFIGURATION
# =============================================================================

# K values to sweep: 1e5 -> 1e1 in steps of 10x
K_VALUES = [1e5, 1e4, 1e3, 1e2, 1e1]

# DF constraint toggle
DF_MODES = [True, False]  # True = DF enabled, False = DF disabled

# Scenarios to run
SCENARIO_INDICES = [4]  # Add more as needed: [2, 4, 16, 17, 18, 19, 20, 21]

# =============================================================================
# FIXED PARAMETERS
# =============================================================================

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/sparrows_scenarios")
base_storage = "/home/vansht/al_aghf/AGHF/ps_aghf/alm_tables/EXP3/BLUE/pewpew"

N = 7
BUFFER_RADIUS = 0.05
joint_spheres = [BUFFER_RADIUS] * N
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-ALM"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
TIMEOUT = 60
MAX_WORKERS_SOLVE = 1
MAX_WORKERS_FWD = 20
fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
j_type = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')

DT = 1e-2
T_TOTAL = 2.0
METHOD_INT = "BDF"

ABS_TOL = 1e-4
REL_TOL = 1e-4
S_MAX = 500
P = 7

# ALM constraint parameters
c_cons_ph1 = 250
k_cons_obs_ph1 = 1e6
k_cons_state_ph1 = 1e5
k_cons_input_ph1 = 1e5

c_cons_ph2 = 250
k_cons_obs = 1e5
k_cons_state = 1e5
k_cons_input = 1e5
k_cons_box = 1e6

stop_criteria = {'value': 2.5, 'type': "A"}

# Constraints
joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])
velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])
x_min = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_max = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
u_min = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
u_max = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')

# =============================================================================
# DATA COLLECTION STORAGE
# =============================================================================

class ExperimentResults:
    """Container for all experiment results"""
    def __init__(self):
        self.results = []
        
    def add_result(self, k_value, df_enabled, scenario_idx, metrics):
        self.results.append({
            'k_value': k_value,
            'df_enabled': df_enabled,
            'scenario_idx': scenario_idx,
            **metrics
        })
    
    def to_dataframe(self):
        return pd.DataFrame(self.results)
    
    def save(self, filepath):
        df = self.to_dataframe()
        df.to_csv(filepath, index=False)
        print(f"Results saved to {filepath}")


def build_constraint_list(k_df, df_enabled, phase="ph2"):
    """Build constraint list with optional DF constraint"""
    constraint_list = []
    
    # Uncomment these as needed for  experiments:
    # constraint_list.append({
    #     "type": "obstacles",
    #     "obstacles_info": obs_mat_values_spheres,
    #     "c_cons_obs": c_cons_ph2 if phase == "ph2" else c_cons_ph1,
    #     "k_cons_obs": k_cons_obs
    # })
    # constraint_list.append({
    #     "type": "state",
    #     "x_lower": x_min.reshape(-1, 1),
    #     "x_upper": x_max.reshape(-1, 1),
    #     "c_cons_state": c_cons_ph2 if phase == "ph2" else c_cons_ph1,
    #     "k_cons_state": k_cons_state
    # })
    # constraint_list.append({
    #     "type": "input",
    #     "u_lower": u_min.reshape(-1, 1),
    #     "u_upper": u_max.reshape(-1, 1),
    #     "c_cons_input": c_cons_ph2 if phase == "ph2" else c_cons_ph1,
    #     "k_cons_input": k_cons_input
    # })
    
    if df_enabled:
        constraint_list.append({
            "type": "DF",
            "k_cons": k_df #sneaky
        })
    
    return constraint_list


def compute_metrics(post_aghf, result_states, t_interp, Xf, u_min, u_max):
    """Compute all metrics from a completed experiment"""
    sol = result_states.sol
    ps_values = sol[-1, :]
    
    q_traj_fwd, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
    U_sol = post_aghf.compute_u_matrix(q_traj_fwd, qd, qdd)
    X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
    u_sq_aghf, _ = post_aghf.compute_u_sq(q_traj_fwd, qd, qdd, DT)
    
    # Forward simulate
    k_pos, k_vel = 10,10
    lam_ode = lambda tau, x: ode_fwd_integrate(
        tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel
    )
    x0 = post_aghf.X0
    t_simul = [t_interp[0], t_interp[-1]]
    solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=METHOD_INT, t_eval=t_interp)
    
    # Compute actual control
    U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))
    for ii in range(solution.y.shape[1]):
        U_actual[ii, :] = get_u_curr(
            t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
            post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel
        )
    
    # Compute metrics
    norm_u_real = np.sum(U_actual * U_actual, axis=1)
    u_sq_real = DT * np.sum(norm_u_real)
    
    x_right_sol = solution.y[:, -1].reshape(-1, 1)
    dif_bc = Xf - x_right_sol
    dif_pos = Xf[:post_aghf.N, 0] - x_right_sol[:post_aghf.N, 0]
    dif_vel = Xf[post_aghf.N:, 0] - x_right_sol[post_aghf.N:, 0]
    
    inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
    inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
    inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)
    
    # Torque constraint violations
    torque_violations_lower = np.sum(U_actual < u_min, axis=0)
    torque_violations_upper = np.sum(U_actual > u_max, axis=0)
    total_torque_violations = np.sum(torque_violations_lower) + np.sum(torque_violations_upper)
    
    max_torque = np.max(np.abs(U_actual), axis=0)
    
    return {
        'u_sq_aghf': u_sq_aghf,
        'u_sq_real': u_sq_real,
        'inf_norm_all': inf_norm_all,
        'inf_norm_pos': inf_norm_pos,
        'inf_norm_vel': inf_norm_vel,
        'total_torque_violations': total_torque_violations,
        'max_torque_joint_1': max_torque[0],
        'max_torque_joint_2': max_torque[1],
        'max_torque_joint_3': max_torque[2],
        'max_torque_joint_4': max_torque[3],
        'max_torque_joint_5': max_torque[4],
        'max_torque_joint_6': max_torque[5],
        'max_torque_joint_7': max_torque[6],
    }, solution, U_actual, U_sol, X_aghf_t, q_traj_fwd

def generate_inf_norm_plots(df, output_dir):
    """Generate dedicated plots for infinity norm metrics (position, velocity, all)"""
    
    df_valid = df[~df.get('error', pd.Series([None]*len(df))).notna()].copy()
    
    if df_valid.empty:
        print("No valid results to plot for inf norm metrics")
        return
    
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    
    # ==========================================================================
    # PLOT 1: Line plots - Inf Norm vs K for all metrics
    # ==========================================================================
    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # Inf Norm Position vs K
        ax = axes[0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['inf_norm_pos'], 
                     marker=marker, linestyle=linestyle, label=label,
                     color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞ (Position)', fontsize=12)
        ax.set_title('Terminal Position Error vs K', fontsize=14)
        ax.legend(fontsize=9)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # Inf Norm Velocity vs K
        ax = axes[1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['inf_norm_vel'], 
                     marker=marker, linestyle=linestyle, label=label,
                     color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞ (Velocity)', fontsize=12)
        ax.set_title('Terminal Velocity Error vs K', fontsize=14)
        ax.legend(fontsize=9)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # Inf Norm All vs K
        ax = axes[2]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['inf_norm_all'], 
                     marker=marker, linestyle=linestyle, label=label,
                     color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞ (All States)', fontsize=12)
        ax.set_title('Terminal State Error (All) vs K', fontsize=14)
        ax.legend(fontsize=9)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "inf_norm_vs_k.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 2: Bar chart comparison - DF ON vs DF OFF
    # ==========================================================================
    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        k_values = sorted(df_scene['k_value'].unique(), reverse=True)
        x = np.arange(len(k_values))
        width = 0.35
        
        df_on = df_scene[df_scene['df_enabled'] == True].set_index('k_value')
        df_off = df_scene[df_scene['df_enabled'] == False].set_index('k_value')
        
        # Position error bar chart
        ax = axes[0]
        pos_on = [df_on.loc[k, 'inf_norm_pos'] if k in df_on.index else np.nan for k in k_values]
        pos_off = [df_off.loc[k, 'inf_norm_pos'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, pos_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, pos_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞ (Position)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Position Error', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
        
        # Velocity error bar chart
        ax = axes[1]
        vel_on = [df_on.loc[k, 'inf_norm_vel'] if k in df_on.index else np.nan for k in k_values]
        vel_off = [df_off.loc[k, 'inf_norm_vel'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, vel_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, vel_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞ (Velocity)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Velocity Error', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
        
        # All states error bar chart
        ax = axes[2]
        all_on = [df_on.loc[k, 'inf_norm_all'] if k in df_on.index else np.nan for k in k_values]
        all_off = [df_off.loc[k, 'inf_norm_all'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, all_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, all_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞ (All States)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: All States Error', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "inf_norm_bar_comparison.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 3: Improvement Ratio (DF ON / DF OFF)
    # ==========================================================================
    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        df_on = df_scene[df_scene['df_enabled'] == True].set_index('k_value')
        df_off = df_scene[df_scene['df_enabled'] == False].set_index('k_value')
        
        common_k = sorted(set(df_on.index) & set(df_off.index), reverse=True)
        
        if len(common_k) == 0:
            continue
        
        x = np.arange(len(common_k))
        
        # Position error ratio
        ax = axes[0]
        ratios_pos = [df_on.loc[k, 'inf_norm_pos'] / df_off.loc[k, 'inf_norm_pos'] 
                     if df_off.loc[k, 'inf_norm_pos'] > 0 else np.nan for k in common_k]
        
        colors_bar = ['green' if r < 1 else 'red' for r in ratios_pos]
        ax.bar(x, ratios_pos, color=colors_bar, alpha=0.8)
        ax.axhline(y=1.0, color='black', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Position Error Ratio\n(< 1 = DF ON better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
        
        # Add value annotations
        for j, (xi, ratio) in enumerate(zip(x, ratios_pos)):
            if not np.isnan(ratio):
                ax.annotate(f'{ratio:.2f}', (xi, ratio), textcoords="offset points", 
                           xytext=(0, 5), ha='center', fontsize=9)
        
        # Velocity error ratio
        ax = axes[1]
        ratios_vel = [df_on.loc[k, 'inf_norm_vel'] / df_off.loc[k, 'inf_norm_vel'] 
                     if df_off.loc[k, 'inf_norm_vel'] > 0 else np.nan for k in common_k]
        
        colors_bar = ['green' if r < 1 else 'red' for r in ratios_vel]
        ax.bar(x, ratios_vel, color=colors_bar, alpha=0.8)
        ax.axhline(y=1.0, color='black', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Velocity Error Ratio\n(< 1 = DF ON better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
        
        for j, (xi, ratio) in enumerate(zip(x, ratios_vel)):
            if not np.isnan(ratio):
                ax.annotate(f'{ratio:.2f}', (xi, ratio), textcoords="offset points", 
                           xytext=(0, 5), ha='center', fontsize=9)
        
        # All states error ratio
        ax = axes[2]
        ratios_all = [df_on.loc[k, 'inf_norm_all'] / df_off.loc[k, 'inf_norm_all'] 
                     if df_off.loc[k, 'inf_norm_all'] > 0 else np.nan for k in common_k]
        
        colors_bar = ['green' if r < 1 else 'red' for r in ratios_all]
        ax.bar(x, ratios_all, color=colors_bar, alpha=0.8)
        ax.axhline(y=1.0, color='black', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: All States Error Ratio\n(< 1 = DF ON better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
        
        for j, (xi, ratio) in enumerate(zip(x, ratios_all)):
            if not np.isnan(ratio):
                ax.annotate(f'{ratio:.2f}', (xi, ratio), textcoords="offset points", 
                           xytext=(0, 5), ha='center', fontsize=9)
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "inf_norm_improvement_ratio.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 4: Combined view - All three norms on same plot
    # ==========================================================================
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # DF ON - all three norms
        ax = axes[0]
        df_on = df_scene[df_scene['df_enabled'] == True].sort_values('k_value')
        
        ax.loglog(df_on['k_value'], df_on['inf_norm_pos'], 'o-', 
                 label='Position', color='blue', markersize=8, linewidth=2)
        ax.loglog(df_on['k_value'], df_on['inf_norm_vel'], 's--', 
                 label='Velocity', color='red', markersize=8, linewidth=2)
        ax.loglog(df_on['k_value'], df_on['inf_norm_all'], '^:', 
                 label='All States', color='green', markersize=8, linewidth=2)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: DF ON - All Inf Norms', fontsize=14)
        ax.legend(fontsize=10)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # DF OFF - all three norms
        ax = axes[1]
        df_off = df_scene[df_scene['df_enabled'] == False].sort_values('k_value')
        
        ax.loglog(df_off['k_value'], df_off['inf_norm_pos'], 'o-', 
                 label='Position', color='blue', markersize=8, linewidth=2)
        ax.loglog(df_off['k_value'], df_off['inf_norm_vel'], 's--', 
                 label='Velocity', color='red', markersize=8, linewidth=2)
        ax.loglog(df_off['k_value'], df_off['inf_norm_all'], '^:', 
                 label='All States', color='green', markersize=8, linewidth=2)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('||error||_∞', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: DF OFF - All Inf Norms', fontsize=14)
        ax.legend(fontsize=10)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "inf_norm_combined.png"), dpi=200)
    plt.close()
    
    print(f"Inf norm plots saved to {output_dir}:")
    print(f"  - inf_norm_vs_k.png")
    print(f"  - inf_norm_bar_comparison.png")
    print(f"  - inf_norm_improvement_ratio.png")
    print(f"  - inf_norm_combined.png")



def run_single_experiment(k_value, df_enabled, scenario_idx, output_dir):
    """Run a single experiment configuration"""
    
    scenario_name = f"scene_{str(scenario_idx).zfill(3)}"
    fp_scene = os.path.join(folder_scenarios, f'{scenario_name}.csv')
    
    # Load scenario
    boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)
    q_start = boxes.q_start.reshape(7)
    q_end = boxes.q_goal.reshape(7)
    qd_start = boxes.q_start * 0.0
    qd_end = boxes.q_start * 0.0
    X0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F').reshape(-1, 1)
    Xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F').reshape(-1, 1)
    
    # Build constraint lists
    constraint_list_ph1 = build_constraint_list(k_value, df_enabled, phase="ph1")
    constraint_list_ph2 = build_constraint_list(k_value, df_enabled, phase="ph2")
    
    # Create parameter sets
    exp_name = f"{RUN_NAME}_{scenario_name}_k{k_value:.0e}_df{df_enabled}"
    
    pset = ParameterSetActivatedCompositeALM(
        p=P, N=N, X0=X0, Xf=Xf, name=exp_name,
        s_max=S_MAX, k=k_value, abs_tol=ABS_TOL, rel_tol=REL_TOL,
        method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS,
        j_type=j_type, fp_urdf=fp_urdf,
        constraint_list=constraint_list_ph2
    )
    
    pset_ph1 = ParameterSetActivatedCompositeALM(
        p=P, N=N, X0=X0, Xf=Xf, name=exp_name,
        s_max=S_MAX, k=k_value, abs_tol=ABS_TOL, rel_tol=REL_TOL,
        method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS,
        j_type=j_type, fp_urdf=fp_urdf,
        constraint_list=constraint_list_ph1
    )
    
    # Create experiment folder
    exp_folder = os.path.join(output_dir, exp_name)
    cleanup_folder(exp_folder)
    
    # Run experiment
    experiment = Experiment(
        parameter_sets_ph2=[pset], 
        timeout=TIMEOUT,
        print_debug=PRINT_DEBUG, 
        folder_store=exp_folder,
        stop_criteria=stop_criteria
    )
    
    result_states, result_multipliers = experiment.run_ALM_two_phase(
        pset,
        pset_ph1=pset_ph1,
        mode="ALM",
        use_jacobian=False,
        skip_ph1=False,
        force_ph2=True,
        return_separate_results=True,
        phase1_only=False
    )
    
    # Compute metrics
    post_aghf = PostAghf(result_states)
    t_interp = np.linspace(-1, 1, int((2 / DT) + 1))
    
    metrics, solution, U_actual, U_sol, X_aghf_t, q_traj_fwd = compute_metrics(
        post_aghf, result_states, t_interp, Xf, u_min, u_max
    )
    # =========================================================================
    # Add solve time metrics
    # =========================================================================
    metrics['t_solve_ph1'] = result_states.t_solve_ph1 if hasattr(result_states, 't_solve_ph1') else np.nan
    metrics['t_solve_ph2'] = result_states.t_solve_ph2 if hasattr(result_states, 't_solve_ph2') else np.nan
    metrics['t_solve_total'] = metrics['t_solve_ph1'] + metrics['t_solve_ph2']
    # Phase 1 metrics
    if experiment.history_s_ph1:
        metrics['ph1_final_AF'] = experiment.history_AF_ph1[-1]
        metrics['ph1_min_AF'] = min(experiment.history_AF_ph1)
        metrics['ph1_final_ceq_max'] = experiment.history_ceq_norm_ph1[-1]
        metrics['ph1_final_ceq_avg'] = experiment.hist_ceq_avg_norm_ph1[-1]
        metrics['ph1_final_s'] = experiment.history_s_ph1[-1]
    else:
        metrics['ph1_final_AF'] = np.nan
        metrics['ph1_min_AF'] = np.nan
        metrics['ph1_final_ceq_max'] = np.nan
        metrics['ph1_final_ceq_avg'] = np.nan
        metrics['ph1_final_s'] = np.nan
    
    # Phase 2 metrics
    if experiment.history_s_ph2:
        metrics['ph2_final_AF'] = experiment.history_AF_ph2[-1]
        metrics['ph2_min_AF'] = min(experiment.history_AF_ph2)
        metrics['ph2_final_ceq_max'] = experiment.history_ceq_norm_ph2[-1]
        metrics['ph2_final_ceq_avg'] = experiment.hist_ceq_avg_norm_ph2[-1]
        metrics['ph2_final_s'] = experiment.history_s_ph2[-1]
    else:
        metrics['ph2_final_AF'] = np.nan
        metrics['ph2_min_AF'] = np.nan
        metrics['ph2_final_ceq_max'] = np.nan
        metrics['ph2_final_ceq_avg'] = np.nan
        metrics['ph2_final_s'] = np.nan
    
    # Add integration history metrics from experiment
    metrics['final_AF'] = experiment.history_AF[-1] if experiment.history_AF else np.nan
    metrics['min_AF'] = min(experiment.history_AF) if experiment.history_AF else np.nan
    metrics['final_ceq_max'] = experiment.history_ceq_norm[-1] if experiment.history_ceq_norm else np.nan
    metrics['final_ceq_avg'] = experiment.hist_ceq_avg_norm[-1] if experiment.hist_ceq_avg_norm else np.nan
    metrics['final_s'] = experiment.history_s[-1] if experiment.history_s else np.nan


    # =========================================================================
    # Save Phase 1 plot
    # =========================================================================
    if experiment.history_s_ph1:
        ph1_plot_filename = os.path.join(output_dir, f"history_ph1_{exp_name}.png")
        experiment.plot_ceq_and_af(ph1_plot_filename, phase='ph1')
    
    # =========================================================================
    # Save Phase 2 plot
    # =========================================================================
    if experiment.history_s_ph2:
        ph2_plot_filename = os.path.join(output_dir, f"history_ph2_{exp_name}.png")
        experiment.plot_ceq_and_af(ph2_plot_filename, phase='ph2')
    
    # =========================================================================
    # Save combined comparison plot
    # =========================================================================
    comparison_base = os.path.join(output_dir, f"history_{exp_name}")
    experiment.plot_both_phases(comparison_base)
    
    # Save integration history plot
    plot_filename = os.path.join(output_dir, f"history_{exp_name}.png")
    experiment.plot_ceq_and_af(plot_filename)
    
    # Save trajectory plots
    save_trajectory_plots(
        post_aghf, solution, t_interp, X_aghf_t, U_actual, U_sol,
        pset.cheb_t, velocity_limit_lower, velocity_limit_upper, u_min, u_max,
        output_dir, exp_name
    )
    
    # Save .mat file
    mat_data = {
        'q_traj_fwd': q_traj_fwd.T,
        'scenario_name': scenario_name,
        'k_value': k_value,
        'df_enabled': df_enabled,
        'solution_t': solution.t.reshape(1, -1),
        'X_spec_t': X_aghf_t,
        'solution_y': solution.y,
        'U_actual': U_actual,
        'U_sol': U_sol,
        'history_s': np.array(experiment.history_s),
        'history_AF': np.array(experiment.history_AF),
        'history_ceq_norm': np.array(experiment.history_ceq_norm),
        'hist_ceq_avg_norm': np.array(experiment.hist_ceq_avg_norm),
    }
    mat_filename = os.path.join(output_dir, f'{exp_name}_results.mat')
    savemat(mat_filename, mat_data)
    
    return metrics



def generate_solve_time_plots(df, output_dir):
    """Generate plots comparing solve times across experiments"""
    
    df_valid = df[~df.get('error', pd.Series([None]*len(df))).notna()].copy()
    
    if df_valid.empty:
        print("No valid results to plot for solve times")
        return
    
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    
    # ==========================================================================
    # PLOT 1: Solve Times vs K (Line Plots)
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # Phase 1 solve time vs K
        ax = axes[0, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 't_solve_ph1' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['t_solve_ph1'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 1 Solve Time (s)', fontsize=12)
        ax.set_title('Phase 1 Solve Time vs K', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
        
        # Phase 2 solve time vs K
        ax = axes[0, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 't_solve_ph2' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['t_solve_ph2'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 2 Solve Time (s)', fontsize=12)
        ax.set_title('Phase 2 Solve Time vs K', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
        
        # Total solve time vs K
        ax = axes[1, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 't_solve_total' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['t_solve_total'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Total Solve Time (s)', fontsize=12)
        ax.set_title('Total Solve Time vs K', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
        
        # Stacked bar: Phase 1 + Phase 2 breakdown
        ax = axes[1, 1]
        k_values = sorted(df_scene['k_value'].unique(), reverse=True)
        x = np.arange(len(k_values))
        width = 0.35
        
        df_on = df_scene[df_scene['df_enabled'] == True].set_index('k_value')
        df_off = df_scene[df_scene['df_enabled'] == False].set_index('k_value')
        
        # DF ON
        ph1_on = [df_on.loc[k, 't_solve_ph1'] if k in df_on.index else 0 for k in k_values]
        ph2_on = [df_on.loc[k, 't_solve_ph2'] if k in df_on.index else 0 for k in k_values]
        
        # DF OFF  
        ph1_off = [df_off.loc[k, 't_solve_ph1'] if k in df_off.index else 0 for k in k_values]
        ph2_off = [df_off.loc[k, 't_solve_ph2'] if k in df_off.index else 0 for k in k_values]
        
        # Stacked bars
        ax.bar(x - width/2, ph1_on, width, label='DF ON - Phase 1', color='steelblue', alpha=0.8)
        ax.bar(x - width/2, ph2_on, width, bottom=ph1_on, label='DF ON - Phase 2', color='lightsteelblue', alpha=0.8)
        ax.bar(x + width/2, ph1_off, width, label='DF OFF - Phase 1', color='coral', alpha=0.8)
        ax.bar(x + width/2, ph2_off, width, bottom=ph1_off, label='DF OFF - Phase 2', color='lightsalmon', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Solve Time (s)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Solve Time Breakdown', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "solve_time_vs_k.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 2: DF ON vs DF OFF Direct Comparison (Bar Charts)
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        k_values = sorted(df_scene['k_value'].unique(), reverse=True)
        x = np.arange(len(k_values))
        width = 0.35
        
        df_on = df_scene[df_scene['df_enabled'] == True].set_index('k_value')
        df_off = df_scene[df_scene['df_enabled'] == False].set_index('k_value')
        
        # Phase 1 comparison
        ax = axes[0, 0]
        t_ph1_on = [df_on.loc[k, 't_solve_ph1'] if k in df_on.index else np.nan for k in k_values]
        t_ph1_off = [df_off.loc[k, 't_solve_ph1'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, t_ph1_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, t_ph1_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 1 Solve Time (s)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Phase 1 Solve Time', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
        
        # Add value labels on bars
        for bar in bars1:
            height = bar.get_height()
            if not np.isnan(height):
                ax.annotate(f'{height:.1f}s', xy=(bar.get_x() + bar.get_width()/2, height),
                           xytext=(0, 3), textcoords="offset points", ha='center', va='bottom', fontsize=8)
        for bar in bars2:
            height = bar.get_height()
            if not np.isnan(height):
                ax.annotate(f'{height:.1f}s', xy=(bar.get_x() + bar.get_width()/2, height),
                           xytext=(0, 3), textcoords="offset points", ha='center', va='bottom', fontsize=8)
        
        # Phase 2 comparison
        ax = axes[0, 1]
        t_ph2_on = [df_on.loc[k, 't_solve_ph2'] if k in df_on.index else np.nan for k in k_values]
        t_ph2_off = [df_off.loc[k, 't_solve_ph2'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, t_ph2_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, t_ph2_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 2 Solve Time (s)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Phase 2 Solve Time', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
        
        for bar in bars1:
            height = bar.get_height()
            if not np.isnan(height):
                ax.annotate(f'{height:.1f}s', xy=(bar.get_x() + bar.get_width()/2, height),
                           xytext=(0, 3), textcoords="offset points", ha='center', va='bottom', fontsize=8)
        for bar in bars2:
            height = bar.get_height()
            if not np.isnan(height):
                ax.annotate(f'{height:.1f}s', xy=(bar.get_x() + bar.get_width()/2, height),
                           xytext=(0, 3), textcoords="offset points", ha='center', va='bottom', fontsize=8)
        
        # Total time comparison
        ax = axes[1, 0]
        t_total_on = [df_on.loc[k, 't_solve_total'] if k in df_on.index else np.nan for k in k_values]
        t_total_off = [df_off.loc[k, 't_solve_total'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, t_total_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, t_total_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Total Solve Time (s)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Total Solve Time', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
        
        for bar in bars1:
            height = bar.get_height()
            if not np.isnan(height):
                ax.annotate(f'{height:.1f}s', xy=(bar.get_x() + bar.get_width()/2, height),
                           xytext=(0, 3), textcoords="offset points", ha='center', va='bottom', fontsize=8)
        for bar in bars2:
            height = bar.get_height()
            if not np.isnan(height):
                ax.annotate(f'{height:.1f}s', xy=(bar.get_x() + bar.get_width()/2, height),
                           xytext=(0, 3), textcoords="offset points", ha='center', va='bottom', fontsize=8)
        
        # Speedup ratio (DF OFF / DF ON) - values > 1 mean DF ON is faster
        ax = axes[1, 1]
        
        common_k = [k for k in k_values if k in df_on.index and k in df_off.index]
        if len(common_k) > 0:
            x_common = np.arange(len(common_k))
            
            speedup_ph1 = [df_off.loc[k, 't_solve_ph1'] / df_on.loc[k, 't_solve_ph1'] 
                          if df_on.loc[k, 't_solve_ph1'] > 0 else np.nan for k in common_k]
            speedup_ph2 = [df_off.loc[k, 't_solve_ph2'] / df_on.loc[k, 't_solve_ph2'] 
                          if df_on.loc[k, 't_solve_ph2'] > 0 else np.nan for k in common_k]
            speedup_total = [df_off.loc[k, 't_solve_total'] / df_on.loc[k, 't_solve_total'] 
                           if df_on.loc[k, 't_solve_total'] > 0 else np.nan for k in common_k]
            
            width_small = 0.25
            ax.bar(x_common - width_small, speedup_ph1, width_small, label='Phase 1', color='steelblue', alpha=0.8)
            ax.bar(x_common, speedup_ph2, width_small, label='Phase 2', color='coral', alpha=0.8)
            ax.bar(x_common + width_small, speedup_total, width_small, label='Total', color='green', alpha=0.8)
            
            ax.axhline(y=1.0, color='red', linestyle='--', linewidth=2, label='No difference')
            ax.set_xlabel('K value', fontsize=12)
            ax.set_ylabel('Speedup Ratio (DF OFF / DF ON)', fontsize=12)
            ax.set_title(f'Scene {scenario_idx}: Speedup from DF\n(>1 means DF ON is faster)', fontsize=12)
            ax.set_xticks(x_common)
            ax.set_xticklabels([f'{k:.0e}' for k in common_k])
            ax.legend(fontsize=8)
            ax.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "solve_time_comparison.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 3: Solve Time vs Performance Trade-off
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # Total solve time vs final ceq_max (Pareto-like plot)
        ax = axes[0, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled]
            marker = 'o' if df_enabled else 's'
            color = 'steelblue' if df_enabled else 'coral'
            label = f"DF {'ON' if df_enabled else 'OFF'}"
            
            scatter = ax.scatter(df_sub['t_solve_total'], df_sub['final_ceq_max'], 
                                marker=marker, s=100, c=[colors[int(np.log10(k)) % 10] for k in df_sub['k_value']],
                                label=label, alpha=0.8, edgecolors=color, linewidths=2)
            
            # Annotate with K values
            for _, row in df_sub.iterrows():
                ax.annotate(f"K={row['k_value']:.0e}", 
                           (row['t_solve_total'], row['final_ceq_max']),
                           textcoords="offset points", xytext=(5, 5), fontsize=7)
        
        ax.set_xlabel('Total Solve Time (s)', fontsize=12)
        ax.set_ylabel('Final ||ceq||_max', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Solve Time vs Constraint Violation', fontsize=14)
        ax.set_yscale('log')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        # Total solve time vs position error
        ax = axes[0, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled]
            marker = 'o' if df_enabled else 's'
            color = 'steelblue' if df_enabled else 'coral'
            label = f"DF {'ON' if df_enabled else 'OFF'}"
            
            ax.scatter(df_sub['t_solve_total'], df_sub['inf_norm_pos'], 
                      marker=marker, s=100, color=color, label=label, alpha=0.8)
            
            for _, row in df_sub.iterrows():
                ax.annotate(f"K={row['k_value']:.0e}", 
                           (row['t_solve_total'], row['inf_norm_pos']),
                           textcoords="offset points", xytext=(5, 5), fontsize=7)
        
        ax.set_xlabel('Total Solve Time (s)', fontsize=12)
        ax.set_ylabel('Position Error (inf norm)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Solve Time vs Position Error', fontsize=14)
        ax.set_yscale('log')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        # Total solve time vs control effort
        ax = axes[1, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled]
            marker = 'o' if df_enabled else 's'
            color = 'steelblue' if df_enabled else 'coral'
            label = f"DF {'ON' if df_enabled else 'OFF'}"
            
            ax.scatter(df_sub['t_solve_total'], df_sub['u_sq_aghf'], 
                      marker=marker, s=100, color=color, label=label, alpha=0.8)
            
            for _, row in df_sub.iterrows():
                ax.annotate(f"K={row['k_value']:.0e}", 
                           (row['t_solve_total'], row['u_sq_aghf']),
                           textcoords="offset points", xytext=(5, 5), fontsize=7)
        
        ax.set_xlabel('Total Solve Time (s)', fontsize=12)
        ax.set_ylabel('Control Effort (u²)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Solve Time vs Control Effort', fontsize=14)
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        # Summary statistics table
        ax = axes[1, 1]
        ax.axis('off')
        
        # Create summary table
        table_data = []
        headers = ['K', 'DF', 't_ph1', 't_ph2', 't_total']
        
        for _, row in df_scene.sort_values(['k_value', 'df_enabled'], ascending=[False, False]).iterrows():
            table_data.append([
                f"{row['k_value']:.0e}",
                'ON' if row['df_enabled'] else 'OFF',
                f"{row['t_solve_ph1']:.2f}s",
                f"{row['t_solve_ph2']:.2f}s",
                f"{row['t_solve_total']:.2f}s"
            ])
        
        table = ax.table(cellText=table_data, colLabels=headers, loc='center', cellLoc='center')
        table.auto_set_font_size(False)
        table.set_fontsize(10)
        table.scale(1.2, 1.5)
        
        # Color code DF ON/OFF
        for i_row, row in enumerate(table_data):
            cell = table[(i_row + 1, 1)]  # DF column
            if row[1] == 'ON':
                cell.set_facecolor('#d4edda')  # Light green
            else:
                cell.set_facecolor('#f8d7da')  # Light red
        
        # Header styling
        for j, header in enumerate(headers):
            table[(0, j)].set_facecolor('#4472c4')
            table[(0, j)].set_text_props(color='white', fontweight='bold')
        
        ax.set_title(f'Scene {scenario_idx}: Solve Time Summary', fontsize=14, pad=20)
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "solve_time_tradeoff.png"), dpi=200)
    plt.close()
    
    print(f"Solve time plots saved to {output_dir}:")
    print(f"  - solve_time_vs_k.png")
    print(f"  - solve_time_comparison.png")
    print(f"  - solve_time_tradeoff.png")

def generate_phase_comparison_plots(df, output_dir):
    """Generate plots comparing Phase 1 and Phase 2 ceq across experiments"""
    
    df_valid = df[~df.get('error', pd.Series([None]*len(df))).notna()].copy()
    
    if df_valid.empty:
        return
    
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    
    # ==========================================================================
    # PLOT: Phase 1 vs Phase 2 ceq comparison
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # Phase 1 ceq_max vs K
        ax = axes[0, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph1_final_ceq_max' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.loglog(df_sub['k_value'], df_sub['ph1_final_ceq_max'], 
                         marker=marker, linestyle=linestyle, label=label,
                         color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 1 ||ceq||_max', fontsize=12)
        ax.set_title('Phase 1: Final Max Constraint Violation', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # Phase 2 ceq_max vs K
        ax = axes[0, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph2_final_ceq_max' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.loglog(df_sub['k_value'], df_sub['ph2_final_ceq_max'], 
                         marker=marker, linestyle=linestyle, label=label,
                         color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 2 ||ceq||_max', fontsize=12)
        ax.set_title('Phase 2: Final Max Constraint Violation', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # Phase 1 ceq_avg vs K
        ax = axes[1, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph1_final_ceq_avg' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.loglog(df_sub['k_value'], df_sub['ph1_final_ceq_avg'], 
                         marker=marker, linestyle=linestyle, label=label,
                         color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 1 ||ceq||_avg', fontsize=12)
        ax.set_title('Phase 1: Final Avg Constraint Violation', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # Phase 2 ceq_avg vs K
        ax = axes[1, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph2_final_ceq_avg' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.loglog(df_sub['k_value'], df_sub['ph2_final_ceq_avg'], 
                         marker=marker, linestyle=linestyle, label=label,
                         color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 2 ||ceq||_avg', fontsize=12)
        ax.set_title('Phase 2: Final Avg Constraint Violation', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "phase_ceq_comparison.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT: Phase 1 vs Phase 2 AF comparison
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # Phase 1 final AF vs K
        ax = axes[0, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph1_final_AF' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['ph1_final_AF'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 1 Final AF', fontsize=12)
        ax.set_title('Phase 1: Final Action Functional', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
        
        # Phase 2 final AF vs K
        ax = axes[0, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph2_final_AF' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['ph2_final_AF'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 2 Final AF', fontsize=12)
        ax.set_title('Phase 2: Final Action Functional', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
        
        # Phase 1 min AF vs K
        ax = axes[1, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph1_min_AF' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['ph1_min_AF'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 1 Min AF', fontsize=12)
        ax.set_title('Phase 1: Minimum Action Functional', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
        
        # Phase 2 min AF vs K
        ax = axes[1, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            if 'ph2_min_AF' in df_sub.columns:
                linestyle = '-' if df_enabled else '--'
                marker = 'o' if df_enabled else 's'
                label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
                ax.semilogx(df_sub['k_value'], df_sub['ph2_min_AF'], 
                           marker=marker, linestyle=linestyle, label=label,
                           color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Phase 2 Min AF', fontsize=12)
        ax.set_title('Phase 2: Minimum Action Functional', fontsize=14)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.invert_xaxis()
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "phase_AF_comparison.png"), dpi=200)
    plt.close()
    
    print(f"Phase comparison plots saved to {output_dir}")
def save_trajectory_plots(post_aghf, solution, t_interp, X_aghf_t, U_actual, U_sol,
                          chebnodes, vel_lower, vel_upper, u_min, u_max, 
                          output_dir, exp_name):
    """Save trajectory, velocity, and torque plots"""
    
    num_cols = 4
    num_rows = math.ceil(post_aghf.N / num_cols)
    
    # Position trajectories
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, solution.y[ii, :], label=f'Integrated q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], '--', label=f'AGHF q_{ii+1}')
        ax.legend()
        ax.set_title(f'Joint {ii+1} Position')
        ax.grid(True, alpha=0.3)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, f"{exp_name}_trajectory.png"), dpi=150)
    plt.close()
    
    # Velocities
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        idx = ii + post_aghf.N
        ax.plot(solution.t, solution.y[idx, :], label=f'Integrated qd_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, idx], '--', label=f'AGHF qd_{ii+1}')
        ax.axhline(y=vel_lower[ii], color='red', linestyle='--', alpha=0.7, label='Limits')
        ax.axhline(y=vel_upper[ii], color='red', linestyle='--', alpha=0.7)
        ax.legend()
        ax.set_title(f'Joint {ii+1} Velocity')
        ax.grid(True, alpha=0.3)
        for node in chebnodes:
            ax.axvline(x=node, linestyle=":", color="gray", linewidth=0.5)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, f"{exp_name}_velocities.png"), dpi=150)
    plt.close()
    
    # Torques
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, U_actual[:, ii], label=f'Actual u_{ii+1}')
        ax.plot(solution.t, U_sol[:, ii], '--', label=f'AGHF u_{ii+1}')
        ax.axhline(y=u_min[ii], color='red', linestyle='--', alpha=0.7, label='Limits')
        ax.axhline(y=u_max[ii], color='red', linestyle='--', alpha=0.7)
        ax.legend()
        ax.set_title(f'Joint {ii+1} Torque')
        ax.grid(True, alpha=0.3)
        for node in chebnodes:
            ax.axvline(x=node, linestyle=":", color="gray", linewidth=0.5)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, f"{exp_name}_torques.png"), dpi=150)
    plt.close()


# =============================================================================
# MAIN EXECUTION
# =============================================================================

def main():
    # Create output directory with timestamp
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = os.path.join(base_storage, f"sweep_experiment_{timestamp}")
    os.makedirs(output_dir, exist_ok=True)
    
    print(f"Output directory: {output_dir}")
    print(f"K values: {K_VALUES}")
    print(f"DF modes: {DF_MODES}")
    print(f"Scenarios: {SCENARIO_INDICES}")
    print("=" * 60)
    
    # Initialize results container
    results = ExperimentResults()
    
    # Total experiments
    total_experiments = len(K_VALUES) * len(DF_MODES) * len(SCENARIO_INDICES)
    current_exp = 0
    
    # Run all experiments
    for scenario_idx in SCENARIO_INDICES:
        for k_value in K_VALUES:
            for df_enabled in DF_MODES:
                current_exp += 1
                print(f"\n[{current_exp}/{total_experiments}] Running: "
                      f"Scene {scenario_idx}, K={k_value:.0e}, DF={df_enabled}")
                print("-" * 40)
                
                try:
                    metrics = run_single_experiment(
                        k_value, df_enabled, scenario_idx, output_dir
                    )
                    results.add_result(k_value, df_enabled, scenario_idx, metrics)
                    
                    print(f"  u²_aghf: {metrics['u_sq_aghf']:.4f}")
                    print(f"  u²_real: {metrics['u_sq_real']:.4f}")
                    print(f"  Final AF: {metrics['final_AF']:.6f}")
                    print(f"  Final ceq_max: {metrics['final_ceq_max']:.6e}")
                    print(f"  Pos error: {metrics['inf_norm_pos']:.6e}")
                    
                except Exception as e:
                    print(f"  ERROR: {e}")
                    results.add_result(k_value, df_enabled, scenario_idx, {
                        'error': str(e)
                    })
    
    # Save final results
    results_path = os.path.join(output_dir, "experiment_results.csv")
    results.save(results_path)
    
    # Generate summary comparison plots
    generate_summary_plots(results.to_dataframe(), output_dir)
    generate_phase_comparison_plots(results.to_dataframe(), output_dir)
    generate_solve_time_plots(results.to_dataframe(), output_dir)  # 
    generate_inf_norm_plots(results.to_dataframe(), output_dir)  # <

    
    print("\n" + "=" * 60)
    print(f"Experiment complete! Results saved to: {output_dir}")


def generate_summary_plots(df, output_dir):
    """Generate comparison plots across all experiments"""
    
    if df.empty or 'error' in df.columns and df['error'].notna().all():
        print("No valid results to plot")
        return
    
    # Filter out failed experiments
    df_valid = df[~df.get('error', pd.Series([None]*len(df))).notna()].copy()
    
    if df_valid.empty:
        return
    
    # Color scheme for scenarios
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    
    # ==========================================================================
    # PLOT 1: Main comparison (2x2)
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # u² AGHF
        ax = axes[0, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.semilogx(df_sub['k_value'], df_sub['u_sq_aghf'], 
                       marker=marker, linestyle=linestyle, label=label, color=colors[i*2 + (0 if df_enabled else 1)])
        ax.set_xlabel('K value')
        ax.set_ylabel('u² (AGHF)')
        ax.set_title('Control Effort (AGHF) vs K')
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        
        # Final AF
        ax = axes[0, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.semilogx(df_sub['k_value'], df_sub['final_AF'], 
                       marker=marker, linestyle=linestyle, label=label, color=colors[i*2 + (0 if df_enabled else 1)])
        ax.set_xlabel('K value')
        ax.set_ylabel('Final Action Functional')
        ax.set_title('Final AF vs K')
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        
        # Position error
        ax = axes[1, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['inf_norm_pos'], 
                     marker=marker, linestyle=linestyle, label=label, color=colors[i*2 + (0 if df_enabled else 1)])
        ax.set_xlabel('K value')
        ax.set_ylabel('Position Error (inf norm)')
        ax.set_title('Terminal Position Error vs K')
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        
        # Velocity error
        ax = axes[1, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['inf_norm_vel'], 
                     marker=marker, linestyle=linestyle, label=label, color=colors[i*2 + (0 if df_enabled else 1)])
        ax.set_xlabel('K value')
        ax.set_ylabel('Velocity Error (inf norm)')
        ax.set_title('Terminal Velocity Error vs K')
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "summary_comparison.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 2: CEQ Constraint Violation Comparison (2x2)
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        # Final ceq_max
        ax = axes[0, 0]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['final_ceq_max'], 
                     marker=marker, linestyle=linestyle, label=label, 
                     color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Final ||ceq||_max', fontsize=12)
        ax.set_title('Maximum Constraint Violation vs K', fontsize=14)
        ax.legend(fontsize=9)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()  # Higher K on left (typically better)
        
        # Final ceq_avg
        ax = axes[0, 1]
        for df_enabled in [True, False]:
            df_sub = df_scene[df_scene['df_enabled'] == df_enabled].sort_values('k_value')
            linestyle = '-' if df_enabled else '--'
            marker = 'o' if df_enabled else 's'
            label = f"Scene {scenario_idx}, DF={'ON' if df_enabled else 'OFF'}"
            ax.loglog(df_sub['k_value'], df_sub['final_ceq_avg'], 
                     marker=marker, linestyle=linestyle, label=label, 
                     color=colors[i*2 + (0 if df_enabled else 1)], markersize=8, linewidth=2)
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Final ||ceq||_avg', fontsize=12)
        ax.set_title('Average Constraint Violation vs K', fontsize=14)
        ax.legend(fontsize=9)
        ax.grid(True, alpha=0.3, which='both')
        ax.invert_xaxis()
        
        # ceq_max: DF ON vs DF OFF direct comparison (bar chart)
        ax = axes[1, 0]
        k_values = sorted(df_scene['k_value'].unique(), reverse=True)
        x = np.arange(len(k_values))
        width = 0.35
        
        df_on = df_scene[df_scene['df_enabled'] == True].set_index('k_value')
        df_off = df_scene[df_scene['df_enabled'] == False].set_index('k_value')
        
        ceq_max_on = [df_on.loc[k, 'final_ceq_max'] if k in df_on.index else np.nan for k in k_values]
        ceq_max_off = [df_off.loc[k, 'final_ceq_max'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, ceq_max_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, ceq_max_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Final ||ceq||_max', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: ||ceq||_max Comparison', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
        
        # ceq_avg: DF ON vs DF OFF direct comparison (bar chart)
        ax = axes[1, 1]
        
        ceq_avg_on = [df_on.loc[k, 'final_ceq_avg'] if k in df_on.index else np.nan for k in k_values]
        ceq_avg_off = [df_off.loc[k, 'final_ceq_avg'] if k in df_off.index else np.nan for k in k_values]
        
        bars1 = ax.bar(x - width/2, ceq_avg_on, width, label='DF ON', color='steelblue', alpha=0.8)
        bars2 = ax.bar(x + width/2, ceq_avg_off, width, label='DF OFF', color='coral', alpha=0.8)
        
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Final ||ceq||_avg', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: ||ceq||_avg Comparison', fontsize=14)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in k_values])
        ax.legend()
        ax.set_yscale('log')
        ax.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "ceq_comparison.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 3: Improvement Ratio (DF ON / DF OFF)
    # ==========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    for i, scenario_idx in enumerate(df_valid['scenario_idx'].unique()):
        df_scene = df_valid[df_valid['scenario_idx'] == scenario_idx]
        
        df_on = df_scene[df_scene['df_enabled'] == True].set_index('k_value')
        df_off = df_scene[df_scene['df_enabled'] == False].set_index('k_value')
        
        common_k = sorted(set(df_on.index) & set(df_off.index), reverse=True)
        
        if len(common_k) == 0:
            continue
        
        # Compute ratios (values < 1 mean DF ON is better)
        ratios_ceq_max = [df_on.loc[k, 'final_ceq_max'] / df_off.loc[k, 'final_ceq_max'] for k in common_k]
        ratios_ceq_avg = [df_on.loc[k, 'final_ceq_avg'] / df_off.loc[k, 'final_ceq_avg'] for k in common_k]
        ratios_pos_err = [df_on.loc[k, 'inf_norm_pos'] / df_off.loc[k, 'inf_norm_pos'] for k in common_k]
        ratios_u_sq = [df_on.loc[k, 'u_sq_aghf'] / df_off.loc[k, 'u_sq_aghf'] for k in common_k]
        
        x = np.arange(len(common_k))
        
        # ceq_max ratio
        ax = axes[0, 0]
        ax.bar(x, ratios_ceq_max, color='steelblue', alpha=0.8)
        ax.axhline(y=1.0, color='red', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: ||ceq||_max Ratio\n(<1 means DF ON is better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
        ax.set_yscale('log')
        
        # ceq_avg ratio
        ax = axes[0, 1]
        ax.bar(x, ratios_ceq_avg, color='steelblue', alpha=0.8)
        ax.axhline(y=1.0, color='red', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: ||ceq||_avg Ratio\n(<1 means DF ON is better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
        ax.set_yscale('log')
        
        # Position error ratio
        ax = axes[1, 0]
        ax.bar(x, ratios_pos_err, color='coral', alpha=0.8)
        ax.axhline(y=1.0, color='red', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: Position Error Ratio\n(<1 means DF ON is better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
        ax.set_yscale('log')
        
        # Control effort ratio
        ax = axes[1, 1]
        ax.bar(x, ratios_u_sq, color='green', alpha=0.8)
        ax.axhline(y=1.0, color='red', linestyle='--', linewidth=2, label='No difference')
        ax.set_xlabel('K value', fontsize=12)
        ax.set_ylabel('Ratio (DF ON / DF OFF)', fontsize=12)
        ax.set_title(f'Scene {scenario_idx}: u² Ratio\n(<1 means DF ON is better)', fontsize=12)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{k:.0e}' for k in common_k])
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "df_improvement_ratio.png"), dpi=200)
    plt.close()
    
    # ==========================================================================
    # PLOT 4: Summary Table as Figure
    # ==========================================================================
    fig, ax = plt.subplots(figsize=(16, 8))
    ax.axis('off')
    
    # Create summary table
    table_data = []
    headers = ['Scenario', 'K', 'DF', 'u²_aghf', 'Final AF', '||ceq||_max', '||ceq||_avg', 'Pos Err', 'Vel Err']
    
    for _, row in df_valid.sort_values(['scenario_idx', 'k_value', 'df_enabled'], 
                                        ascending=[True, False, False]).iterrows():
        table_data.append([
            f"{row['scenario_idx']:.0f}",
            f"{row['k_value']:.0e}",
            'ON' if row['df_enabled'] else 'OFF',
            f"{row['u_sq_aghf']:.4f}",
            f"{row['final_AF']:.6f}",
            f"{row['final_ceq_max']:.2e}",
            f"{row['final_ceq_avg']:.2e}",
            f"{row['inf_norm_pos']:.2e}",
            f"{row['inf_norm_vel']:.2e}"
        ])
    
    table = ax.table(cellText=table_data, colLabels=headers, loc='center', cellLoc='center')
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1.2, 1.5)
    
    # Color code DF ON/OFF
    for i, row in enumerate(table_data):
        cell = table[(i+1, 2)]  # DF column
        if row[2] == 'ON':
            cell.set_facecolor('#d4edda')  # Light green
        else:
            cell.set_facecolor('#f8d7da')  # Light red
    
    # Header styling
    for j, header in enumerate(headers):
        table[(0, j)].set_facecolor('#4472c4')
        table[(0, j)].set_text_props(color='white', fontweight='bold')
    
    plt.title('Experiment Results Summary', fontsize=16, fontweight='bold', pad=20)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "results_table.png"), dpi=200, bbox_inches='tight')
    plt.close()
    
    print(f"Summary plots saved to {output_dir}:")
    print(f"  - summary_comparison.png")
    print(f"  - ceq_comparison.png")
    print(f"  - df_improvement_ratio.png")
    print(f"  - results_table.png")
    
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "summary_comparison.png"), dpi=200)
    plt.close()
    
    print(f"Summary plots saved to {output_dir}/summary_comparison.png")


if __name__ == "__main__":
    main()