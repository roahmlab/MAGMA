import numpy as np
import time
import pinocchio as pin
from scipy.io import loadmat
import aghf.aghf_pybind as aghf_pybind

# uncomment the timing code in update_NMT of cpp/src/PybindWrapper.cpp to see the timing information
# auto start = std::chrono::high_resolution_clock::now();
# ...
# auto stop = std::chrono::high_resolution_clock::now();
# auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
# std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";

num_samples = 1000

# kinova
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf"
model = pin.buildModelFromUrdf(fp_urdf)
j_type = (3 * np.ones(shape=(model.nv, 1))).astype(dtype=np.double, order='F')

# multiple link pendulums
# n_links = 7
# fp_urdf = "../../../AGHF_comparisons/urdfs/pendulums/pen-" + str(n_links) + ".urdf"
# model = pin.buildModelFromUrdf(fp_urdf)
# j_type = (2 * np.ones(shape=(model.nv, 1))).astype(dtype=np.double, order='F')

# create an aghf_pybind instance
k = 1e5
aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)

# read inputs from mat file
input_data = loadmat('../../../AGHF_comparisons/configs/x_xd_xdd_for_timing.mat')

# take the first 2*NB elements of the input as the state vectors
x = input_data['xs'][:, :2*model.nv].copy(order='F')
dx = input_data['xs'][:, :2*model.nv].copy(order='F')
ddx = input_data['xdds'][:, :2*model.nv].copy(order='F')
dx_ds = np.zeros(shape=(num_samples, 2*model.nv), order='F')

aghf_wrapper.update_NMT(x, dx, ddx, num_samples, dx_ds)
