# Generate random scenarios that go from "easy" to "hard" (swingup) for the 5-link pendulum.

import numpy as np
import os
from ps_aghf.utils import generate_random_float
from ps_aghf.utils import save_to_pickle
import ipdb

N_vec = [1, 2, 3, 4, 5]
n_cone = 5
n_lower_plane = 4
n_swingup = 1
n_scenarios = n_cone + n_lower_plane + n_swingup

FN_FOLDER = "data_all_pendulum_easy_hard"
FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_DATA = "pendulum_ic_easy_hard.pkl"
FP_DATA = os.path.join(FP_FOLDER_STORE, FN_DATA)

N_to_data = {}

for N in N_vec:
    X0_mat = np.zeros(shape=(2*N, n_scenarios), dtype=np.double, order='F')
    Xf_mat = np.zeros(shape=(2*N, n_scenarios), dtype=np.double, order='F')
    for ii in range(n_scenarios):
        if ii < n_cone:
            if N >= 1:
                X0_mat[0, ii] = generate_random_float(-np.pi/2 -np.pi/4, -np.pi/2 + np.pi/4)
                Xf_mat[0, ii] = generate_random_float(np.pi/2 -np.pi/4, np.pi/2 + np.pi/4)
            if N >= 2:
                X0_mat[1, ii] = generate_random_float(-np.pi/5, np.pi/5)
                Xf_mat[1, ii] = generate_random_float(-np.pi/5, np.pi/5)
            if N >= 3:
                X0_mat[2, ii] = generate_random_float(-np.pi/6, np.pi/6)
                Xf_mat[2, ii] = generate_random_float(-np.pi/6, np.pi/6)
            if N >= 4:
                X0_mat[3, ii] = generate_random_float(-np.pi/7, np.pi/7)
                Xf_mat[3, ii] = generate_random_float(-np.pi/7, np.pi/7)
            if N >= 5:
                X0_mat[4, ii] = generate_random_float(-np.pi/8, np.pi/8)
                Xf_mat[4, ii] = generate_random_float(-np.pi/8, np.pi/8)
        elif ii < n_cone + n_lower_plane:
            if N >= 1:
                X0_mat[0, ii] = generate_random_float(-np.pi/2 -np.pi/4, -np.pi/2 + np.pi/4)
                Xf_mat[0, ii] = generate_random_float(-np.pi/2 -np.pi/2, -np.pi/2 + np.pi/2)
            if N >= 2:
                X0_mat[1, ii] = generate_random_float(-np.pi/5, np.pi/5)
                Xf_mat[1, ii] = generate_random_float(-np.pi/5, np.pi/5)
            if N >= 3:
                X0_mat[2, ii] = generate_random_float(-np.pi/6, np.pi/6)
                Xf_mat[2, ii] = generate_random_float(-np.pi/6, np.pi/6)
            if N >= 4:
                X0_mat[3, ii] = generate_random_float(-np.pi/7, np.pi/7)
                Xf_mat[3, ii] = generate_random_float(-np.pi/7, np.pi/7)
            if N >= 5:
                X0_mat[4, ii] = generate_random_float(-np.pi/8, np.pi/8)
                Xf_mat[4, ii] = generate_random_float(-np.pi/8, np.pi/8)
        else:
            X0_mat[0, ii] = -np.pi / 2
            Xf_mat[0, ii] = np.pi / 2

    N_to_data[N] = (X0_mat, Xf_mat)

# save to pickle
if not os.path.exists(FP_FOLDER_STORE):
    os.makedirs(FP_FOLDER_STORE)
save_to_pickle(N_to_data, FP_DATA)
print(f"Data saved in {FP_DATA}")
