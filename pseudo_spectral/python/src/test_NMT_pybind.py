import numpy as np
import matplotlib.pyplot as plot
import time
import aghf.aghf_pybind as aghf_pybind

NB = 2

k = 10
# urdf_filename = "../../../AGHF_comparisons/urdfs/kinova.urdf"
urdf_filename = "/home/roahmlab/Documents/AGHF/aghf_c/urdf_aghf/urdf/dpend_v6.urdf"

# Rotation of the joints
j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

aghf_wrapper = aghf_pybind.AghfPybindWrapper(urdf_filename, k, j_type)

obstacles = np.array([[0.0,  0.0,  0.0,  0.5], \
                      [1.75, 0.0,  0.75, 0.5], \
                      [0.75, 0.0,  2.0,  0.5], \
                      [1,    0.0, -0.5,  0.5]], order='F')

tau = 1
aghf_wrapper.set_obstacles(obstacles, tau)

Nt = 10
x = np.ones((Nt, 2*NB), order='F')
dx = -2*np.ones((Nt, 2*NB), order='F')
ddx = 5*np.ones((Nt, 2*NB), order='F')
dx_ds = np.zeros((Nt, 2*NB), order='F')

aghf_wrapper.update_NMT(x, dx, ddx, Nt, dx_ds)

print(dx_ds)