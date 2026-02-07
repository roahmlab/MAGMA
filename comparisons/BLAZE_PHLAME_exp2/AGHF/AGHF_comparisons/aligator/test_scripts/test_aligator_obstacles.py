import os
import math
import ipdb

from aligator_wrapper.run_urdf import prepare_run
from aligator_wrapper.run_urdf import run_aligator
import aligator

from scipy.io import loadmat
from scipy.io import savemat
import example_robot_data
import numpy as np
from aligator import manifolds

MAX_THREADS = 10
FP_URDF = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/kinova.urdf")

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )

scenario_idx = 8

# robot_name = "double_pendulum_continuous" # kinova_gen3
robot_name = "kinova_gen3"
robot = example_robot_data.load(robot_name)

fp_mat = os.path.join(FOLDER_SCENARIOS, f"scenario_{scenario_idx}.mat")
data_scenario = loadmat(fp_mat)

obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
n_obstacles = obstacles.shape[1]
# Transpose required because of the way the c++ wrapper expects the matrix
# obs_mat should be (n_obstacles, 4)

# Form initial conditions from the .mat file
# q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
# N = q_traj.shape[1]
# q_start = q_traj[0, :].reshape(N, 1)
# q_end = q_traj[-1, :].reshape(N, 1)
# qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
# qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
# x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
# xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

# override initial and final conditions
space = manifolds.MultibodyPhaseSpace(robot.model)

x0 = np.concatenate([robot.q0, np.zeros(7)])
x0[2] = 0.18
xf = space.neutral()
xf[:3] = (0.9, 0.8, 1.0)

weight_x = 1e-4
weight_u = 1.0
weight_xf = 0.0
weight_obs = 1.0


dt = 1e-2
t_total = 2.0

frame_names = [f"joint_{ii}" for ii in range(1, 8)]
n_nodes = int( math.ceil(t_total / dt) )


# init_xs = [np.ones(14) for _ in range(n_nodes+1)]
# init_us = [np.ones(7) for _ in range(n_nodes)]

ode_dynamics = aligator.dynamics.MultibodyFreeFwdDynamics(space)
dynamics_model = aligator.dynamics.IntegratorSemiImplEuler(ode_dynamics, dt)

init_us = [np.zeros(7) for _ in range(n_nodes)]
init_xs = aligator.rollout(dynamics_model, x0, init_us).tolist()

# init_xs = [x0] * (n_nodes+1)
# init_us = [np.zeros(7)] * (n_nodes)

solver, problem = prepare_run(np.zeros(7), x0, xf, obstacles, frame_names, robot, dt, t_total, weight_x, weight_u, weight_xf, max_threads=MAX_THREADS)



res = run_aligator(solver, problem, init_xs, init_us)

q_res = np.array(res.xs)[:, 0 : 7]

data_mat = {
    "q_traj_fwd": q_res,
    "fp_urdf": FP_URDF,
    "obs_mat": obstacles,
}
savemat("test_scripts/temp_storage/data_aligator_test.mat", data_mat)
ipdb.set_trace()
# q_traj_fwd
# fp_urdf
# obs_mat











