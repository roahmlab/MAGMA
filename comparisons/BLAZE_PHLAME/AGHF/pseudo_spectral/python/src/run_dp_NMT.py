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
import aghf.aghf_pybind as aghf_pybind

np.random.seed(seed=123)

NB = 2

x0 = np.array([-np.pi/2, 0.0, 0.0, 0.0], order='F', dtype=np.float64)[:, np.newaxis]
xf = np.array([np.pi/2, 0.0, 0.0, 0.0], order='F', dtype=np.float64)[:, np.newaxis]

s_max = 100
s_span = [0, s_max]
k = 100
N = 5
abs_tol = 1e-10
rel_tol = 1e-10
fp_urdf = "/home/cesarramos/repos/AGHF/aghf_c/urdf_aghf/urdf/dpend_v6.urdf"
dt = 1e-2
max_steps = 1e8
print_debug = True
model = pin.buildModelFromUrdf(fp_urdf)

j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
t = np.arange(-1, 1 + dt, dt)
result_ds = np.zeros((N + 1, 2*NB), dtype=np.double, order='F') # A container to avoid memory reallocations
chebnodes, D, D2 = get_chebnodes_Ds(N)

q_func, q_mat = get_q_func_q_mat(t, N)
aps = generate_line_ic(N, NB, x0, xf, D)
extra_args = {'print_debug': print_debug, 'chebnodes': chebnodes, 'q_func': q_func,
              'model': model}

aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)

def right_hand_side(s_value, aps, dxds):
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    # ipdb.set_trace()
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]

t_ini = time.time()
output = odeint(rhsfun=right_hand_side, tout=s_span, y0=aps, method='cvode', 
                max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False,
                linsolver='dense')
time_solve = time.time() - t_ini
sol = output.values.y
print("time solve: ", time_solve)