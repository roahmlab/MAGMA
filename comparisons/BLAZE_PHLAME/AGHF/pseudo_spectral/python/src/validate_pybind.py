import numpy as np
import aghf_pybind
from aghf.rhs_computation import update_dxds_pino
import ipdb
import pinocchio as pin
import time


NB = 7
num_samples = 12
fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
k = 1e5
N_TRIALS = int(1e4)

def run_timing(n_trials, fp_urdf, NB, num_samples, k):
    time_py = np.zeros(n_trials)
    time_cpp = np.zeros(n_trials)
    # err = np.zeros(n_trials)
    model = pin.buildModelFromUrdf(fp_urdf)

    for ii in range(n_trials):
        if ii % 1000 == 0:
            print(f"{ii+1} / {n_trials}")
        x = np.random.randn(num_samples, 2*NB).astype(dtype=np.float64, order='F')
        xd = np.random.randn(num_samples, 2*NB).astype(dtype=np.float64, order='F')
        xdd = np.random.randn(num_samples, 2*NB).astype(dtype=np.float64, order='F')
        dx_ds = np.zeros(shape=(num_samples, 2*NB)).astype(dtype=np.float64, order='F')
        D_dot = np.random.randn(NB, NB).astype(np.float64, order='F')
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, NB, k)
        model_bi = pin.buildModelFromUrdf(fp_urdf)
        x_bi = x.copy(order='F')
        xd_bi = xd.copy(order='F')
        xdd_bi = xdd.copy(order='F')
        dx_ds_bi = dx_ds.copy(order='F')
        D_dot_bi = D_dot.copy(order='F')

        t_ini = time.time()
        update_dxds_pino(model, num_samples, NB, k, x, xd, xdd, dx_ds)
        t_py = time.time() - t_ini
        results = aghf_wrapper.update_NM(x_bi, xd_bi, xdd_bi, num_samples, dx_ds_bi)
        ipdb.set_trace()

        t_ini = time.time()
        err = np.linalg.norm(dx_ds - dx_ds_bi)
        # print("Error: ", err)
        t_cpp = time.time() - t_ini        

        time_py[ii] = t_py
        time_cpp[ii] = t_cpp
    return time_py, time_cpp

time_py, time_cpp = run_timing(N_TRIALS, fp_urdf, NB, num_samples, k)
print(np.mean(time_py) / np.mean(time_cpp))
ipdb.set_trace()
# model = pin.buildModelFromUrdf(fp_urdf)
# x = np.random.randn(num_samples, 2*NB).astype(dtype=np.float64, order='F')
# xd = np.random.randn(num_samples, 2*NB).astype(dtype=np.float64, order='F')
# xdd = np.random.randn(num_samples, 2*NB).astype(dtype=np.float64, order='F')
# dx_ds = np.zeros(shape=(num_samples, 2*NB)).astype(dtype=np.float64, order='F')
# D_dot = np.random.randn(NB, NB).astype(np.float64, order='F')

# aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, NB, k)
# model_bi = pin.buildModelFromUrdf(fp_urdf)
# x_bi = x.copy(order='F')
# xd_bi = xd.copy(order='F')
# xdd_bi = xdd.copy(order='F')
# dx_ds_bi = dx_ds.copy(order='F')
# D_dot_bi = D_dot.copy(order='F')

# t_ini = time.time()
# update_dxds_pino(model, num_samples, NB, k, x, xd, xdd, dx_ds)
# t_py = time.time() - t_ini
# results = aghf_wrapper.update_NM(x_bi, xd_bi, xdd_bi, D_dot_bi, num_samples, dx_ds_bi)

# t_ini = time.time()
# err = np.linalg.norm(dx_ds - dx_ds_bi)
# t_cpp = time.time() - t_ini

# print("Err: ", err)
# print("time python: ", t_py)
# print("time cpp: ", t_cpp)

