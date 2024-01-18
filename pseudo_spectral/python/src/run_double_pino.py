import numpy as np
from utils.cheb import cheb_diff
import matplotlib.pyplot as plt
import sympy as sp
from scikits.odes.odeint import odeint
from aghf.pde import rhs_pde
from aghf.sym_gen import NM_2p_cm
import ipdb
from scikits.odes import ode
import time
import ipdb
from sympy import symbols
from sympy import chebyshevt
from sympy import diff
from sympy import lambdify
from utils.extra import apply_func_to_vector
from sympy import Matrix
from aghf.pde import rhs_pde_pino
from utils.cheb import cheb_interp
import pinocchio as pin
import scipy

# Parameters for the double pendulum
NB = 2  # number of bodies, 2 since we have two links in the double pendulum
Nact = 2
x0 = np.array([-np.pi/2, 0.1, 0, 0])[:, np.newaxis]  # initial angle and velocity at t = -1
xf = np.array([np.pi/2, -0.5, 0, 0])[:, np.newaxis]
s_max = 100
s_span = [0, s_max]
k = 1e5  # this is the penalty term to ensure that x and xdot are related to one another

# Parameters of spectral discretization
# N-1 is the number of Chebyshev collocation nodes that are being solved for
# during the optimization
N = 11

# compute the chebyshev nodes, differentiation matrix, truncated moments, and cheb poly evaluation on chebnodes

# note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
chebnodes = np.cos(np.pi * np.arange(N + 1) / N).reshape(-1, 1)

D = cheb_diff(chebnodes,N)  # this is used to compute the first derivative
# D2 = D**2; # use this to compute the second derivative
D2 = np.linalg.matrix_power(D, 2)


# aps = np.array([
#     1.28519699465037,
#     0.999597662505843,
#     0.713998330361317,
#     0.428398998216790,
#     0.142799666072263,
#     -0.142799666072263,
#     -0.428398998216790,
#     -0.713998330361317,
#     -0.999597662505843,
#     -1.28519699465037,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     4.87248008075998,
#     1.48000024221033,
#     1.47716031708697,
#     1.03078120132084,
#     1.03024392811422,
#     1.03024392811422,
#     1.03078120132084,
#     1.47716031708697,
#     1.48000024221033,
#     4.87248008075999,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0,
#     0
# ])

aps = np.array([
    1.2851969946503699611892632022507,
    0.99959766250584330314720471286166,
    0.71399833036131664510514622347261,
    0.42839899821678998706308773408357,
    0.14279966607226332902102924469452,
    -0.14279966607226332902102924469452,
    -0.42839899821678998706308773408357,
    -0.71399833036131664510514622347261,
    -0.99959766250584330314720471286166,
    -1.2851969946503699611892632022507,
    -0.44545454545454545454545454545455,
    -0.39090909090909090909090909090909,
    -0.33636363636363636363636363636364,
    -0.28181818181818181818181818181818,
    -0.22727272727272727272727272727273,
    -0.17272727272727272727272727272727,
    -0.11818181818181818181818181818182,
    -0.063636363636363636363636363636364,
    -0.0090909090909090909090909090909091,
    0.045454545454545454545454545454545,
    4.8724800807599759622235069400631,
    1.4800002422103331056746355898213,
        1.477160317086967822319820697885,
    1.0307812013208401680230963393115,
    1.0302439281142161675575152912643,
    1.0302439281142170557359349913895,
    1.0307812013208392798446766391862,
        1.477160317086967822319820697885,
    1.4800002422103286647825370891951,
    4.8724800807599866203645433415659,
    -0.93057514796369633636174967250554,
    -0.28265922518997288470643525215564,
    -0.28211683944429832848754813312553,
    -0.19686470812369738503377902816283,
    -0.19676209649974563120622406131588,
    -0.19676209649974740756306346156634,
    -0.1968647081236967188999642530689,
    -0.28211683944429855053215305815684,
    -0.2826592251899717744834106269991,
    -0.9305751479636978906739841477247,
     
])

result_ds = np.empty((N+1, 2*NB), dtype=np.double) # A container to avoid memory reallocations

# functions required to generate trajectory for all time
dt = 1e-2
r = symbols('r')
q_func = lambdify(r, Matrix([chebyshevt(i, r) for i in range(N+1)]), 'numpy')
t = np.arange(-1, 1 + dt, dt)
q_mat = apply_func_to_vector(q_func, t)

print_debug = True
extra_args = {'print_debug': print_debug, 'chebnodes': chebnodes, 'q_func': q_func}

fp_dpend = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/dpend_v6.urdf"
model = pin.buildModelFromUrdf(fp_dpend)

def right_hand_side(s_value, aps, dxds):
    res = rhs_pde_pino(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, model, **extra_args)
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]
    # ipdb.set_trace()

t_ini = time.time()
output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', 
                max_steps=1e6, atol=1e-10, rtol=1e-10)
time_solve = time.time() - t_ini

sol = output.values.y
final_coeffs = sol[-1, :]
aps_helper = np.reshape(final_coeffs, (N-1, NB * 2), 'F')
x = np.vstack([xf.T, aps_helper, x0.T])

result_traj = np.zeros(shape=(t.shape[0], 2*NB))
for ii in range(2 * NB):
    result_traj[:, ii] = q_mat @ cheb_interp(x[:, ii])

# figure; subplot(2,2,1); plot( t, q_mat * chebinterp(x(:,1))); hold on;
# subplot(2,2,2); plot( t, q_mat * chebinterp(x(:,2)));
# subplot(2,2,3); plot( t, q_mat * chebinterp(x(:,3)));
# subplot(2,2,4); plot( t, q_mat * chebinterp(x(:,4)));

# ipdb.set_trace()
print("t solve: ", time_solve)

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
