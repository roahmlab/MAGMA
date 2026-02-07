## A script that will run just a single swingup trial for a specified pendulum model

import numpy as np
from scipy.io import loadmat
from scipy.io import savemat
import time
import os
from run_urdf import run_croco
import math
import inspect
from run_urdf import make_dict_storage
from run_urdf import save_to_pickle
import ipdb
from datetime import datetime


base_name_nlink = "5link-pendulum"
folder_name = "storage_5link"
current_date_time = datetime.now()
# Format the date in a human-readable way
curr_date = current_date_time.strftime("%B %d, %Y %H:%M:%S")
fp_base = f"{base_name_nlink}_curr-date={curr_date}_t-solve="
fp_base = os.path.join(os.getcwd(), folder_name, fp_base)

if not os.path.exists(folder_name):
        os.makedirs(folder_name)

FOLDER_STORE = os.path.join(os.getcwd(), folder_name)
FP_DATA = os.path.join(os.getcwd(), "../","configs/random_config_pendulumns.mat") #assumes you're running script from Crocoddyl base folder

NUM_TRIALS = 1

data_all = loadmat(FP_DATA)

# parameters for crocodyl, common for all runs
t_final = 2.0
dt_vec = [1e-2]
weight_x = 1e-2
weight_u = 1e-3
weight_xf = 1e3

n_link_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}

# import pdb; pdb.set_trace()

for dt in dt_vec:
    N = math.ceil(t_final / dt)
    for n_links in range(5, 6):

        robot_name = n_link_to_robot_name[n_links]

        for trail_idx in range(1, NUM_TRIALS + 1):
            x0 = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
            x0[0, 0] = -np.pi / 2
            xf = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
            xf[0, 0] = np.pi / 2
            u0 = np.zeros(shape=(n_links, 1)).astype(dtype=np.double, order='F')
            uf = np.zeros(shape=(n_links, 1)).astype(dtype=np.double, order='F')
            u_traj_length = int(t_final/dt)
            x_traj_length = u_traj_length + 1
            init_xs_arr = (np.linspace(x0,xf,num=x_traj_length)).squeeze()
            init_us_arr = (np.linspace(u0,uf,num=u_traj_length)).squeeze()
            init_xs = [init_xs_arr[i, :] for i in range(init_xs_arr.shape[0])]
            init_us = [init_us_arr[i, :] for i in range(init_us_arr.shape[0])]
            # import pdb; pdb.set_trace()
            X, U, t_solve = run_croco(x0, xf, weight_x=weight_x, weight_u=weight_u, 
                weight_xf=weight_xf, robot_name=robot_name, dt=dt, N=N, init_xs=init_xs, init_us=init_us)
            # import pdb; pdb.set_trace()
            cost_helper = inspect.getsource(run_croco)
            res = make_dict_storage(x0, xf, weight_x, weight_u, weight_xf, robot_name, dt,
                N, X, U, t_solve, cost_helper,init_xs,init_us)
            res['n_links'] = n_links
            res['trail_idx'] = trail_idx

            # ipdb.set_trace()
            fn_store = f"ps-aghf_n-links={n_links}-trail={trail_idx}-dt={dt}.pkl"
            fp_store = os.path.join(FOLDER_STORE, fn_store)
            save_to_pickle(res, fp_store)
            print(f"dt: {dt}, n_links: {n_links}, trail_idx: {trail_idx}")
