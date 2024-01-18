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

# Parameters for the double pendulum
g_v = 9.81  # gravity
l_v = 1.0  # length of the pendulum
m_v = 1.0  # mass of the pendulum
NB = 2  # number of bodies, 2 since we have two links in the double pendulum
Nact = 2
x0 = np.array([-np.pi/2, 0.1, 0, 0])[:, np.newaxis]  # initial angle and velocity at t = -1
xf = np.array([np.pi/2, -0.5, 0, 0])[:, np.newaxis]
s_max = 100
s_span = [0, s_max]
K = 1e5  # this is the penalty term to ensure that x and xdot are related to one another
output = 0  # if this is 1 then we output the value of the action functional and dx/ds at each step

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

result_ds = np.empty((N+1, 2*NB), dtype=np.double) # A container to avoid memory reallocations

# Generate functions required to compute the lagrangian at each step
# q = matlabFunction(chebyshevT([0:N],r));
# q_mat = apply_func_to_vector(q, t);
dt = 1e-2
r = symbols('r')
q_func = lambdify(r, Matrix([chebyshevt(i, r) for i in range(N+1)]), 'numpy')
t = np.arange(-1, 1 + dt, dt)
q_mat = apply_func_to_vector(q_func, t)


# aghf_alm = lambda (s_value, y, dyds) : 
print_debug = True
extra_args = {'print_debug': print_debug, 'q_func': q_func, 'chebnodes': chebnodes}

def right_hand_side(s_value, y, dyds):
    # Implement this as a lambda when time.

    """
    User's right hand side function
    """
    res = rhs_pde(s_value, y, D, D2, K, x0, xf, N, NB, result_ds, **extra_args)
    # dyds = res
    # dyds = -np.ones(40)
    for ii in range(dyds.shape[0]):
        dyds[ii] = res[ii]

t_ini = time.time()
output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', 
                max_steps=1e6, atol=1e-15, rtol=1e-15)
# output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', 
#                 atol=1e-15, rtol=1e-15)
time_solve = time.time() - t_ini

sol = output.values.y

print("t solve: ", time_solve)
# print(output.values.y)
# print(output.values.y.shape[0])
# plt.plot(sol[0, :10])
# print(sol.shape)
# print(sol[1, 10:20].shape)
# plt.plot(sol[1, 10:20])
# plt.show()

