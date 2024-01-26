import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import ipdb
import time
from scipy.io import savemat
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf.aghf_pybind as aghf_pybind

# def test_rhs():        
#     s_value = 0.0
#     D = np.random.rand(N+1, N+1).astype(dtype=np.double, order='F')
#     D2 = np.random.rand(N+1, N+1).astype(dtype=np.double, order='F')
#     result_py = np.zeros((N+1, 2*NB), dtype=np.double)
#     result_cpp = np.zeros((N+1, 2*NB), dtype=np.double, order='F')

#     rhs_py, helper_py = rhs_pde_pino(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, model, **extra_args)
#     rhs_cpp, helper_cpp =  rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
#     ipdb.set_trace()

NB = 7

x0 = np.array([0, 0.5, 0, -0.5, 0, 0, 0,   # position
               0, 0,   0, 0,    0, 0, 0],       # velocity
              order='F')[:, np.newaxis]

xf = np.array([0, -0.5, 0, 0.5, 0, 0, 0,   # position
               0,  0,   0, 0,   0, 0, 0],       # velocity
              order='F')[:, np.newaxis]

# obstacles = np.array([[0, 0, 0.9, 0.1], \
#                       [0, -0.3, 0.9, 0.1], \
#                       [0, -0.6, 0.9, 0.1], \
#                       [0, 0.3, 0.9, 0.1], \
#                       [0, 0.6, 0.9, 0.1]], order='F')
obstacles = np.array([[0, 0, 0.9, 0.1]], order='F')

s_max = 100.0
s_span = [0, s_max]
k = 1e5
N = 5
abs_tol = 1e-10
rel_tol = 1e-10
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf"
dt = 1e-2
max_steps = 1e8
print_debug = False
model = pin.buildModelFromUrdf(fp_urdf)
# Rotation of the joints
j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

t = np.arange(-1, 1 + dt, dt)
result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F') # A container to avoid memory reallocations
chebnodes, D, D2 = get_chebnodes_Ds(N)

q_func, q_mat = get_q_func_q_mat(t, N)
aps = generate_line_ic(N, NB, x0, xf, D)
extra_args = {'print_debug': print_debug, 'chebnodes': chebnodes, 'q_func': q_func,
              'model': model}

aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)

obstacleavoidance_tau = 1e-2
aghf_wrapper.set_obstacles(obstacles, obstacleavoidance_tau)

# rhs_pde_pino_cpp(s, aps, D, D2, k, x0, xf, N, NB, dx_ds, aghf_wrapper, **kwargs):
# @profile
def right_hand_side(s_value, aps, dxds):
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    # ipdb.set_trace()
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]

# Validate RHS python vs cpp
# rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)



BACKEND = 'SCIKITS'

if BACKEND == 'SCIKITS':
    t_ini = time.time()
    output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', 
                    max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False,
                    linsolver='dense')
    time_solve = time.time() - t_ini
    sol = output.values.y
    print("time solve: ", time_solve)

final_coeffs = sol[-1, :]
aps_helper = np.reshape(final_coeffs, (N-1, NB * 2), 'F')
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
# rhs_pde_pino_cpp(0, aps_helper, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
# cout = result_ds.T.flatten()
print("norm dx/ds solution: ", np.linalg.norm(final_coeffs))
# print(result_ds.shape)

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