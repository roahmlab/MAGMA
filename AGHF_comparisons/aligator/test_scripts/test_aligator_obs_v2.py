


import numpy as np
import example_robot_data as erd
import pinocchio as pin
import aligator
from aligator import manifolds
import os
from scipy.io import loadmat
from scipy.io import savemat

from aligator_wrapper.run_urdf import gen_init_guess_from_q_traj
from aligator_wrapper.run_urdf import prepare_run
from aligator_wrapper.run_urdf import run_aligator


FP_URDF = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/kinova.urdf")
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
scenario_idx = 8

t_total = 2.0
robot = erd.load("kinova_gen3")
rmodel = robot.model
rdata = robot.data
nq = rmodel.nq
nv = rmodel.nv
nu = rmodel.nq # fully actuated
ROT_NULL = np.eye(3)

print("nq: ", nq)
print("nv :", nv)

space = manifolds.MultibodyPhaseSpace(rmodel)
ndx = space.ndx
print("space.ndx: ", space.ndx)

ode_dynamics = aligator.dynamics.MultibodyFreeFwdDynamics(space)
print("ode_dynamics.isUnderactuated(): ", ode_dynamics.isUnderactuated)
print("ode_dynamics.ntau: ", ode_dynamics.ntau)

dt = 1e-3
Tf = 2.0
n_steps = int(Tf / dt)

print("nsteps: {:d}".format(n_steps))
dynamics_model = aligator.dynamics.IntegratorSemiImplEuler(ode_dynamics, dt)

fp_mat = os.path.join(FOLDER_SCENARIOS, f"scenario_{scenario_idx}.mat")
data_scenario = loadmat(fp_mat)
obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
n_obstacles = obstacles.shape[1]
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
N = q_traj.shape[1]
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

# x0 = np.concatenate([robot.q0, np.zeros(nv)])
# x0[2] = 0.18
# xf = space.neutral()
# xf[:3] = (0.9, 0.8, 1.0)
# obstacles = np.random.randn(4, 2)


# tau = pin.rnea(rmodel, rdata, robot.q0, np.zeros(nv), np.zeros(nv))
# u0, _, _, _ = np.linalg.lstsq(np.eye(nu), tau, rcond=-1)
# print("u0: ", u0)
# init_us = [u0] * n_steps
# init_xs = aligator.rollout(dynamics_model, x0, init_us)
frame_names = [f"joint_{ii}" for ii in range(1, 8)]


init_xs, init_us = gen_init_guess_from_q_traj(q_traj, N, n_steps, x0, xf)

# With this converged in 178 iterations
u0 = np.zeros(7)
# Weights in the cost function
w_u = 1.0 * dt
w_x = 1.0 * dt
w_xf = 10
solver, problem = prepare_run(u0, x0, xf, obstacles, frame_names, robot, dt, t_total, w_x, w_u, w_xf, max_threads=1, tol=1e-2,
                                 max_iters=1000, mu_init=0.01)

res, t_solve = run_aligator(solver, problem, init_xs, init_us)
print("t_solve: ", t_solve)
q_res = np.array(res.xs)[:, 0 : 7]

data_mat = {
    "q_traj_fwd": q_res,
    "fp_urdf": FP_URDF,
    "obs_mat": obstacles,
}
savemat("test_scripts/temp_storage/data_aligator_test.mat", data_mat)

# Weights in the cost function
# w_u = 1.0
# w_x = 1e-4  
# w_xf = 1e-4
# res = prepare_run_v2(init_xs, init_us, u0, x0, xf, obstacles, frame_names, robot, dt, t_total, w_x, w_u, w_xf, max_threads=100, tol=1e-3,
#                      max_iters=1000)