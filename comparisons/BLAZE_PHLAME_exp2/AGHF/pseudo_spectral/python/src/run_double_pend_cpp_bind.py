import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import time
import ipdb
import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import ipdb
import time
import ipdb
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf_pybind

NB = 2
Nact = 2

x0 = np.array([-np.pi/2, 0.0, 0.0, 0.0], order='F', dtype=np.float64)[:, np.newaxis]
xf = np.array([np.pi/2, 0.0, 0.0, 0.0], order='F', dtype=np.float64)[:, np.newaxis]

s_max = 1.0
s_span = [0, s_max]
k = 50000.0
N = 11
abs_tol = 1e-10
rel_tol = 1e-10
fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/dpend_v6.urdf"
dt = 1e-2
max_steps = 1e8
print_debug = False
model = pin.buildModelFromUrdf(fp_urdf)

# Not sure about the following line for the double pendulum's urdf I created
j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

t = np.arange(-1, 1 + dt, dt)
result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F') # A container to avoid memory reallocations
chebnodes, D, D2 = get_chebnodes_Ds(N)

q_func, q_mat = get_q_func_q_mat(t, N)
aps = generate_line_ic(N, NB, x0, xf, D)
extra_args = {'print_debug': print_debug, 'chebnodes': chebnodes, 'q_func': q_func,
              'model': model}

aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, NB, k, j_type)

def right_hand_side(s_value, aps, dxds):
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    # ipdb.set_trace()
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]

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