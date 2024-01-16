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


# Parameters for the double pendulum
g_v = 9.81  # gravity
l_v = 1.0  # length of the pendulum
m_v = 1.0  # mass of the pendulum
NB = 2  # number of bodies, 2 since we have two links in the double pendulum
Nact = 2
x0 = np.array([-np.pi/2, 0, 0, 0])[:, np.newaxis]  # initial angle and velocity at t = -1
xf = np.array([np.pi/2, 0, 0, 0])[:, np.newaxis]
s_max = 100
s_span = [0, s_max]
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

result_ds = np.empty((N+1, 2*NB), dtype=np.double) # A container to avoid memory reallocations


def right_hand_side(s_value, y, dyds):
    # Implement this as a lambda when time.

    """
    User's right hand side function
    """
    res = rhs_pde(s_value, y, D, D2, K, x0, xf, N, NB, result_ds, print_debug=False)
    # dyds = res
    # dyds = -np.ones(40)
    for ii in range(dyds.shape[0]):
        dyds[ii] = res[ii]
    # ipdb.set_trace()

    # print("s_value value: %f norm(dyds): %f norm(y): %f" % (s_value, np.linalg.norm(dyds), np.linalg.norm(y)))
    # dyds


# rhs_func = lambda t, y, ydot: y_doaghf.rhs()

# s_span = [0, 100]
        
# Generate functions required to compute the lagrangian at each step
# q = matlabFunction(chebyshevT([0:N],r));
# q_mat = apply_func_to_vector(q, t);
from sympy import Matrix
from sympy.vector import Vector

dt = 1e-2
r = symbols('r')
q_func = lambdify(r, Matrix([chebyshevt(i, r) for i in range(N+1)]), 'numpy')
t = np.arange(-1, 1 + dt, dt)
q_mat = apply_func_to_vector(q_func, t)

t_ini = time.time()
output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', max_steps=1e8, atol=1e-10, rtol=1e-10)
time_solve = time.time() - t_ini

sol = output.values.y

# print("t solve: ", time_solve)
# # print(output.values.y)
# # print(output.values.y.shape[0])
# # plt.plot(sol[0, :10])
# # print(sol.shape)
# print(sol[1, 10:20].shape)
# plt.plot(sol[1, 10:20])
# plt.show()

from aghf.pde import integrand_act

curr_t = -0.999998905151684
K = 100000.0
# data from matlab
data_x = [
    [1.5707963267949, 0, 0, 0],
    [1.28519699797565, 7.98116840727229e-19, 4.87248000004333, 4.83203830168609e-09],
    [0.999597661602849, -7.23775616001832e-19, 1.48000025350491, 1.29680091456498e-09],
    [0.713998330823428, 1.88599307072436e-19, 1.47716031446786, 1.02745967712044e-09],
    [0.428398997897804, -1.40687273419493e-19, 1.03078120187159, 4.4553852451387e-10],
    [0.142799666341658, 5.96489774547466e-21, 1.03024392788918, 1.55725401242234e-10],
    [-0.142799666341658, 9.8863489509978e-21, 1.03024392804367, -1.52694010458306e-10],
    [-0.428398997897804, -1.4626918662104e-19, 1.03078120232277, -4.55202906459056e-10],
    [-0.713998330823428, 2.00355714517509e-19, 1.47716031548711, -1.00736988821169e-09],
    [-0.999597661602849, -7.59973649215452e-19, 1.48000025481677, -1.32222716748874e-09],
    [-1.28519699797565, 8.29556800700987e-19, 4.87248000496934, -5.00225879100909e-09],
    [-1.5707963267949, 0, 0, 0]
]

# Convert the list to a NumPy array
x = np.array(data_x)

data_dx = [
    [9.80240868194339, -4.79747644128419e-17, -223.865988844131, -2.31543538541744e-07],
    [4.8724800737283, 1.08850033705102e-18, -40.5695287493516, -3.51248827753681e-08],
    [1.48000026479944, 7.61354169169609e-18, 35.1410764770464, 3.18531473449169e-08],
    [1.47716030657172, -7.33580014185668e-18, -14.6821448103541, -8.30019883653553e-09],
    [1.03078120614085, 5.55677390184499e-18, 11.970764763727, 6.1916046027492e-09],
    [1.03024392669806, -4.96965655659385e-18, -9.56947963863714, -2.62513360730702e-10],
    [1.03024392669806, 4.99971064492927e-18, 9.56947963898658, -4.35095249556722e-10],
    [1.03078120614085, -5.65929865794134e-18, -11.9707647700528, 6.43726292507079e-09],
    [1.47716030657172, 7.54620549676455e-18, 14.6821448189284, -8.81759479528732e-09],
    [1.48000026479943, -7.79448123040619e-18, -35.1410765097549, 3.3446211907739e-08],
    [4.8724800737283, -1.30965018526938e-18, 40.5695287852328, -3.65085459872644e-08],
    [9.80240868194338, 5.01798711865833e-17, 223.865989080012, -2.3936826643098e-07]
]

# Convert the list to a NumPy array
dx = np.array(data_dx)

L = integrand_act(curr_t, q_func, x, dx, K)
print(L)
