import numpy as np
from utils.cheb import cheb_diff
import matplotlib.pyplot as plt
import sympy as sp
from scikits.odes.odeint import odeint
from aghf.pde import rhs
from aghf.sym_gen import NM_2p_cm
import ipdb
from scikits.odes import ode
import time
import ipdb


# Parameters for the double pendulum
g_v = 9.81  # gravity
l_v = 1.0  # length of the pendulum
m_v = 1.0  # mass of the pendulum
NB = 2  # number of bodies, 2 since we have two links in the double pendulum
Nact = 2
x0 = np.array([-np.pi/2, 0, 0, 0])[:, np.newaxis]  # initial angle and velocity at t = -1
xf = np.array([np.pi/2, 0, 0, 0])[:, np.newaxis]
s_span = np.array([0, 100])
K = 1e5  # this is the penalty term to ensure that x and xdot are related to one another
output = 0  # if this is 1 then we output the value of the action functional and dx/ds at each step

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


aps = np.array([
    1.28519699465037,
    0.999597662505843,
    0.713998330361317,
    0.428398998216790,
    0.142799666072263,
    -0.142799666072263,
    -0.428398998216790,
    -0.713998330361317,
    -0.999597662505843,
    -1.28519699465037,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    4.87248008075998,
    1.48000024221033,
    1.47716031708697,
    1.03078120132084,
    1.03024392811422,
    1.03024392811422,
    1.03078120132084,
    1.47716031708697,
    1.48000024221033,
    4.87248008075999,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0
])


def right_hand_side(s_value, y, dyds):
    """
    User's right hand side function
    """
    res = rhs(s_value, y, D, D2, K, x0, xf, N, NB, print_debug=False)
    # dyds = res
    # dyds = -np.ones(40)
    for ii in range(dyds.shape[0]):
        dyds[ii] = res[ii]
    # ipdb.set_trace()

    # print("s_value value: %f norm(dyds): %f norm(y): %f" % (s_value, np.linalg.norm(dyds), np.linalg.norm(y)))
    # dyds


# rhs_func = lambda t, y, ydot: y_doaghf.rhs()

tout = np.linspace(0, 1)

# output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode')
# output = odeint(rhsfun=right_hand_side, tout=[0, 1], y0=aps, method='cvode')
# options = {'rtol': 1e-12, 'atol': 1e-12}

# output = odeint(rhsfun=right_hand_side, tout=[0, 1], y0=aps, method='cvode', **options)
# # output = odeint(rhsfun=right_hand_side, tout=[0, 1], y0=aps, **options)
# res = output.values.y[-1]
# x = res[:res.shape[0]//2]
# x
# solver = ode('cvode', right_hand_side, old_api=False, max_steps=1000000, rtol=1e-15, atol=1e-15)
# solution = solver.solve([0.0, 1e10], aps)
# print(solution.values.t)


t_ini = time.time()
output = odeint(rhsfun=right_hand_side, tout=[0, 100], y0=aps, method='cvode', max_steps=1e8, atol=1e-10, rtol=1e-10)
time_solve = time.time() - t_ini

sol = output.values.y

print("t solve: ", time_solve)
# print(output.values.y)
# print(output.values.y.shape[0])
# plt.plot(sol[0, :10])
# print(sol.shape)
print(sol[1, 10:20].shape)
plt.plot(sol[1, 10:20])
plt.show()

