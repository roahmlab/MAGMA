import numpy as np
import time
import pinocchio as pin
from scipy.io import loadmat
from pybinding_lib import aghf_pybind
from pathlib import Path
import sys

# uncomment the timing code in update_NMT of cpp/src/PybindWrapper.cpp to see the timing information
# auto start = std::chrono::high_resolution_clock::now();
# ...
# auto stop = std::chrono::high_resolution_clock::now();
# auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
# std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";

num_samples = 1000
n_links = [2,3,4,5,6,7,22]
k = 1e5

for n_link_i in n_links:
    # n_link_i = n_links[i]
    
    if n_link_i < 7:
        # multiple link pendulums
        fp_urdf = Path("../../AGHF_comparisons/urdfs/pendulums/pen-" + str(n_link_i) + ".urdf")
    elif n_link_i == 7:  
        # kinova
        fp_urdf = Path("../../AGHF_comparisons/urdfs/kinova.urdf")
    elif n_link_i == 22:
        # digit
        fp_urdf = Path("../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf")
    else:
        print("The specified number of links", n_link_i,"does not currently have a robot mapped to it", file=sys.stderr)
        
    abs_fp_urdf = fp_urdf.resolve().as_posix() # gets absolute path and makes it a string
    model = pin.buildModelFromUrdf(abs_fp_urdf)
    j_type = (3 * np.ones(shape=(model.nv, 1))).astype(dtype=np.double, order='F')

    num_ps_nodes = num_samples
    
    D_ps = np.random.rand(num_ps_nodes, num_ps_nodes).astype(dtype=np.double, order='F')
    D2_ps = np.random.rand(num_ps_nodes, num_ps_nodes).astype(dtype=np.double, order='F')

    # create an aghf_pybind instance
    # aghf_wrapper = aghf_pybind.AghfPybindWrapper(abs_fp_urdf, k, j_type)
    aghf_wrapper = aghf_pybind.AghfPybindWrapper(abs_fp_urdf, k, j_type, D_ps, D2_ps)

    # read inputs from mat file
    input_data = loadmat('../../AGHF_comparisons/configs/x_xd_xdd_RHS_benchmark_experiment.mat')

    # take the first 2*NB elements of the input as the state vectors
    x = input_data['xs'][:, :2*model.nv].copy(order='F')
    dx = input_data['xds'][:, :2*model.nv].copy(order='F')
    ddx = input_data['xdds'][:, :2*model.nv].copy(order='F')
    dx_ds = np.zeros(shape=(num_samples, 2*model.nv), order='F')
    NMT_jac = np.zeros(shape=(2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes), order='F')
    
    aghf_wrapper.update_NMT_aug(x, dx, ddx, num_samples, dx_ds)
    aghf_wrapper.get_NMT_jac(x, dx, ddx, num_samples, NMT_jac)
    