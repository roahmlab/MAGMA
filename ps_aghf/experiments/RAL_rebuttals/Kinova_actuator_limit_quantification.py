# Run AGHF Kinova example

from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import interpolate_matrix
from scipy.integrate import solve_ivp
from ps_aghf.aghf import PostAghf
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.plotting import plot_along_s_span_from_vecs
import math

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy.io import savemat, loadmat


dt = 1e-2  # Time step size for integrating the u^2
t_interp = np.linspace(-1, 1, int((2 / dt) + 1))

# Kinova actuator limits
u_min = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
u_max = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')


# Manually generate an array of u's assuming you are applying max control inputs throughout
# the entire trajectory
u = np.repeat(u_max, repeats=201, axis=0)

# compute u_sq
if len(u.shape) == 1:
    u_sq = np.sum(u * u, axis=0) * dt
else:
    norm_u_real = np.sum(u * u, axis=1)
    # riemman sum to integrate
    u_sq = dt * np.sum(norm_u_real)

import pdb; pdb.set_trace()