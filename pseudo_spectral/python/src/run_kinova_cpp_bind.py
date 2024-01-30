import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import ipdb
import time
from scipy.io import savemat
import scipy.io
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf.aghf_pybind as aghf_pybind
from scipy.interpolate import interp1d
from aghf.pde import generate_ic_from_q_traj
import os
from utils.cheb import get_resultant_trajectory


# def get_resultant_trajectory(ps_values, N, NB, x0, xf, t, q_mat):
#     # ps_values: does not have initial and final node
#     # solution: from scikits.odes
#     aps_helper = np.reshape(ps_values, (N-1, NB * 2), 'F')
#     x = np.vstack([xf.T, aps_helper, x0.T])

#     result_traj = np.zeros(shape=(t.shape[0], 2*NB))
#     for ii in range(2 * NB):
#         result_traj[:, ii] = q_mat @ cheb_interp(x[:, ii])

#     # # do the plotting
#     num_states = result_traj.shape[1] // 2
#     q_states = result_traj[:, :num_states]
#     q_dot_states = result_traj[:, num_states:]
#     return result_traj, q_states, q_dot_states

fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf"
model = pin.buildModelFromUrdf(fp_urdf)
NB = model.nv

x0 = np.array([0, 0.5, 0, -0.5, 0, 0, 0,   # position
               0, 0,   0, 0,    0, 0, 0],  # velocity
              order='F')[:, np.newaxis]

xf = np.array([0, -0.5, 0, 0.5, 0, 0, 0,   # position
               0,  0,   0, 0,   0, 0, 0],  # velocity
              order='F')[:, np.newaxis]

# obstacles = np.array([[0, 0, 0.9, 0.1], \
#                       [0, -0.3, 0.9, 0.1], \
#                       [0, -0.6, 0.9, 0.1], \
#                       [0, 0.3, 0.9, 0.1], \
#                       [0, 0.6, 0.9, 0.1]], order='F')
obstacles = np.array([[-0.12986, -0.02849, 0.828, 0.05]], order='F')
# obstacles = None

position_limits_lower = np.array([-1000.0, -2.41, -1000.0, -2.66, -1000.0, -2.23, -1000.0])
position_limits_upper = np.array([ 1000.0,  2.41,  1000.0,  2.66,  1000.0,  2.23,  1000.0])
velocity_limits_lower = np.array([-1.3963, -1.3963, -1.3963, -1.3963, -1.2218, -1.2218, -1.2218])
velocity_limits_upper = np.array([ 1.3963,  1.3963,  1.3963,  1.3963,  1.2218,  1.2218,  1.2218])
state_limits_lower = np.hstack([position_limits_lower, velocity_limits_lower])
state_limits_upper = np.hstack([position_limits_upper, velocity_limits_upper])

obstacleavoidance_tau = 1e-2
stateLimits_tau = 1e-2

s_max = 100.0
s_span = [0, s_max]
k = 1e4
N = 11
abs_tol = 1e-10
rel_tol = 1e-10

dt = 1e-2
max_steps = 1e8
print_debug = False
# Rotation of the joints
j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
log_fn = 'log_kinova.txt'

t = np.arange(-1, 1 + dt, dt)
result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F') # A container to avoid memory reallocations
chebnodes, D, D2 = get_chebnodes_Ds(N)

q_func, q_mat = get_q_func_q_mat(t, N)

# Generate a straight line trajectory
_, aps_stacked = generate_line_ic(N, NB, x0, xf, D)
# aps_stacked[2, 3] = np.pi / 6
# aps_stacked[3, 3] = np.pi / 6
aps_stacked[1 : -1, 3] = np.pi / 2
# aps_stacked[1 : -1, 1] = -np.pi / 2
# aps_stacked[1 : -1, 3] = np.pi / 2

aps = aps_stacked.T.flatten()

# ipdb.set_trace()
# aps_stacked[:,  1:6] = np.pi/4
# aps_stacked[:, 0] = np.pi / 2
# aps_stacked[:, -1] = -np.pi / 2
# aps_stacked[1 : -1 :,  1] = np.pi/4
# aps = aps_stacked.T.flatten()
# aps = np.random.rand( (N-1) * 2 * NB)
# ipdb.set_trace()


# ipdb.set_trace()


# Generate an initial trajectory from the armor solution
# fn_armour = 'kinova_result_armour.mat'
# data_mat = scipy.io.loadmat(fn_armour)
# q_arm = data_mat['q']
# qd_arm = data_mat['q_d']
# interp_q, interp_dq, aps, query_times, t_arm = generate_ic_from_q_traj(q_arm, chebnodes, D)
result_traj_ini, q_states_ini, q_dot_states_ini = get_resultant_trajectory(aps, N, NB, x0, xf, t, q_mat)
# store initial q, q_dot
savemat('init_kinova_result.mat', {'q': q_states_ini, 'q_d': q_dot_states_ini, 'aps': aps})

# ipdb.set_trace()


# Plotting initial trajectory in joint space

# plt.plot(t_arm, q_arm)
# plt.plot(query_times, interp_q, 'o', label='Interpolated values from armour')
# plt.title("q from armour")
# plt.show()

# plt.plot(t_arm, qd_arm)
# plt.plot(query_times, interp_dq, 'o', label='Interpolated values from armour')
# plt.title("qd from armour")
# plt.show()

extra_args = {'print_debug': print_debug, 'chebnodes': chebnodes, 'q_func': q_func,
              'model': model, 'log_fn': log_fn}
if os.path.exists(log_fn):
    os.remove(log_fn)
    with open(log_fn, 'w'):
        pass

aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)


# NO STATE LIMITS
# aghf_wrapper.set_state_limits(state_limits_lower, state_limits_upper, stateLimits_tau)

if obstacles is not None:
    aghf_wrapper.set_obstacles(obstacles, obstacleavoidance_tau)

# rhs_pde_pino_cpp(s, aps, D, D2, k, x0, xf, N, NB, dx_ds, aghf_wrapper, **kwargs):
# @profile
def right_hand_side(s_value, aps, dxds):
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    # ipdb.set_trace()
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]

# Integrate the AGHF
t_ini = time.time()
# ipdb.set_trace()
output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', 
                max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False,
                linsolver='dense')
time_solve = time.time() - t_ini
sol = output.values.y
print("time solve: ", time_solve)

final_coeffs = sol[-1, :]
# store the solution in a mat file
# data_mat = {'aps': final_coeffs, 'x0': x0, 'xf': xf, 'NB': NB, 'N': N}
# savemat('kinova_soln.mat', data_mat)
# ipdb.set_trace()


aps_helper = np.reshape(final_coeffs, (N-1, NB * 2), 'F')
ipdb.set_trace()

x = np.vstack([xf.T, aps_helper, x0.T])

result_traj = np.zeros(shape=(t.shape[0], 2*NB))
for ii in range(2 * NB):
    result_traj[:, ii] = q_mat @ cheb_interp(x[:, ii])

# do the plotting
num_states = result_traj.shape[1] // 2
q_states = result_traj[:, :num_states]
q_dot_states = result_traj[:, num_states:]

# save the results
savemat('kinova_result.mat', {'q': q_states, 'q_d': q_dot_states})

# Get the solution
# ipdb.set_trace()
rhs_pde_pino_cpp(0, final_coeffs, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
dx_ds = result_ds.T.flatten()

# print("norm dx/ds solution: ", np.linalg.norm( dx_ds ))
# print(result_ds.shape)
x_sol = np.reshape(final_coeffs, (N-1, NB*2), 'F')
x_sol = np.vstack([xf.T, x_sol, x0.T])
xd_sol = D @ x_sol
dif_qdots = x_sol[ :, NB : ] - xd_sol[ :, : NB ]
print("norm (dif_qdots): ", np.linalg.norm(dif_qdots))

# ipdb.set_trace()

# Create subplots with two rows and one column
fig, axs = plt.subplots(2, num_states, figsize=(15, 8), sharex=True)

# Plot q states in the first row
for i in range(num_states):
    axs[0, i].plot(t, q_states[:, i], label=f'q{i+1}')
    axs[0, i].set_ylabel(f'q{i+1}')
    axs[0, i].legend()
    axs[0, i].grid(True)

# Plot q_dot states in the second row
for i in range(num_states):
    axs[1, i].plot(t, q_dot_states[:, i], label=f'q_dot{i+1}', linestyle='dashed')
    axs[1, i].set_xlabel('Time')
    axs[1, i].set_ylabel(f'q_dot{i+1}')
    axs[1, i].legend()
    axs[1, i].grid(True)

plt.suptitle('Subplots of q and q_dot States Over Time')
plt.tight_layout()
plt.show()
    
# elif BACKEND == 'SCIPY':
#     args_solve_ivp = {
#         'method': 'BDF',
#         'rtol': rel_tol,
#         'atol': abs_tol,
#     }
#     t_ini = time.time()
#     sol = solve_ivp(right_hand_side_scipy, s_span, aps, **args_solve_ivp)
#     time_solve = time.time() - t_ini

