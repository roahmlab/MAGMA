import pandas as pd
import matplotlib.pyplot as plt
import os
from scipy.io import loadmat
import math
import numpy as np
import ipdb


from aligator_wrapper.run_urdf import gen_init_guess_from_q_traj
from aligator_wrapper.kinova_obstacles import get_x0_xf_obstacles




fp_soln = "/home/cesarramos/repos/AGHF/AGHF_comparisons/aligator/storage/chunks_kinova_constrained_obstacles_from_scenarios_aligator_timeout_20min/chunk_18/kinova_constrained-sc_idx=8-k_cont=10.0-weight_x=0.0001-weight_u=0.01-weight_xf=10.0-dt=0.001-robot_name=kinova_gen3-tol=0.01data_soln.pkl"
# fp_soln = "/home/cesarramos/repos/AGHF/AGHF_comparisons/aligator/storage/chunks_kinova_constrained_obstacles_from_scenarios_aligator_timeout_20min/chunk_0/kinova_constrained-sc_idx=11-k_cont=10.0-weight_x=0.0001-weight_u=0.0001-weight_xf=1.0-dt=0.001-robot_name=kinova_gen3-tol=1e-06data_soln.pkl"

data = pd.read_pickle(fp_soln)

X = data['X'] # n_samples. x dimension
X_fwd = data['fwd_soln']['y'].T
t = data['fwd_soln']['t']
N = 7
t_total = 2.0
dt = 1e-3

# obtain the initial guess
folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
scenario_idx = 8
fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
data_scenario = loadmat(fp_mat)
x0, xf, _ = get_x0_xf_obstacles(scenario_idx, folder_scenarios)
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
num_times = math.ceil(t_total / dt)
init_xs, init_us = gen_init_guess_from_q_traj(q_traj, N, num_times, x0, xf)
X_init = np.array(init_xs).squeeze()

# ipdb.set_trace()

# Create figure for joint positions
fig_pos, axes_pos = plt.subplots(7, 1, figsize=(10, 15), sharex=True)
fig_pos.suptitle('Joint Positions')

for i in range(7):
    axes_pos[i].plot(t, X[:, i], label=f'q_{i+1} from X', color='blue')
    axes_pos[i].plot(t, X_fwd[:, i], label=f'q_{i+1} from X_fwd', color='red')
    axes_pos[i].plot(t, X_init[:, i], label=f'q_{i+1} from X init', color='green')

    axes_pos[i].legend()
    axes_pos[i].set_ylabel(f'q_{i+1} (rad)')
    axes_pos[i].grid(True)

axes_pos[-1].set_xlabel('Time (s)')

# Create figure for joint velocities
fig_vel, axes_vel = plt.subplots(7, 1, figsize=(10, 15), sharex=True)
fig_vel.suptitle('Joint Velocities')

for i in range(7):
    axes_vel[i].plot(t, X[:, i+7], label=f'q_{i+1} from X', color='blue')
    axes_vel[i].plot(t, X_fwd[:, i+7], label=f'q_{i+1} from X_fwd', color='red')
    axes_vel[i].plot(t, X_init[:, i+7], label=f'q_{i+1} from X init', color='green')


    axes_vel[i].legend()
    axes_vel[i].set_ylabel(f'q_{i+1} (rad/s)')
    axes_vel[i].grid(True)

axes_vel[-1].set_xlabel('Time (s)')

plt.tight_layout()
plt.show()