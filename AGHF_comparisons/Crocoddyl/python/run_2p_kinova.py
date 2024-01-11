"""
We run croco on the double pendulum and on the kinova arm.
For the double pendulum it will be the swingup problem.
For the kinova it will be transitioning from two arbitrary [q; qd] values.
"""

from run_urdf import store_result
from run_urdf import run_croco
from run_urdf import make_dict_storage
import numpy as np
import math
import os
import inspect
from datetime import datetime


def run_double_pendulum(fp):
    x0 = np.array([np.pi/2, 0.0, 0.0, 0.0])
    xf = np.array([-np.pi/2, 0.0, 0.0, 0.0])
    weight_x = 1e-2
    weight_u = 1e-3
    weight_xf = 1e3
    robot_name = "custom_double_pendulum"
    t_final = 1
    dt = 1e-4
    # N = t_final
    N = math.ceil(t_final / dt)
    X, U, t_solve = run_croco(x0, xf, weight_x=weight_x, weight_u=weight_u, 
                              weight_xf=weight_xf, robot_name=robot_name,
                              dt=dt, N=N)
    print("t_solve: ", t_solve)
    cost_helper = inspect.getsource(run_croco)
    dict_parameters = make_dict_storage(x0, xf, weight_x, weight_u, 
                                         weight_xf, robot_name, dt,
                                         N, X, U, t_solve, cost_helper)
    fp = fp + str(t_solve)
    store_result(dict_parameters, fp)

def run_kinova(fp):
    x0 = np.array([-1.0, -1.0, -1.0, -1.0,-1.0, -1.0, -1.0,  -2.48810803,   0.17484752,   5.44867024, -10.67093101,
            3.74048155,  -1.46462768,   2.42287559])
    xf = np.array([-4.66060394, -2.40998571,  6.21577519,  1.68012623,  5.866344  ,
        -2.22999715, -0.14888382, -3.10241871, -0.8535074 , -6.6003043 , -1.06186214,  3.59863419,
        -3.54590153,  3.28717275])    
    weight_x = 1e-2
    weight_u = 1e-3
    weight_xf = 1e3
    robot_name = "kinova_gen3"
    t_final = 1
    dt = 1e-4
    # N = t_final
    N = math.ceil(t_final / dt)
    X, U, t_solve = run_croco(x0, xf, weight_x=weight_x, weight_u=weight_u, 
                              weight_xf=weight_xf, robot_name=robot_name,
                              dt=dt, N=N)
    print("t_solve: ", t_solve)
    cost_helper = inspect.getsource(run_croco)
    dict_parameters = make_dict_storage(x0, xf, weight_x, weight_u, 
                                         weight_xf, robot_name, dt,
                                         N, X, U, t_solve, cost_helper)
    fp = fp + str(t_solve)
    store_result(dict_parameters, fp) 

def test_main():
    run_double_pendulum()

def main():
    # We will run each method 100 times for timing reasons
    n_runs = 100
    base_name_dp = "double-pendulum"
    base_name_kinova = "kinova"
    folder_name = "storage_dondozo_2p_kinova"

    if not os.path.exists(folder_name):
        os.makedirs(folder_name)

    # run the double pendulum
    for ii in range(n_runs):
        # Get the current date and time
        current_date_time = datetime.now()
        # Format the date in a human-readable way
        curr_date = current_date_time.strftime("%B %d, %Y %H:%M:%S")
        fp_base = f"{base_name_dp}_curr-date={curr_date}_t-solve="
        fp_base = os.path.join(os.getcwd(), folder_name, fp_base)
        run_double_pendulum(fp_base)
        
    
    # run the kinova
    for ii in range(n_runs):
        # Get the current date and time
        current_date_time = datetime.now()
        # Format the date in a human-readable way
        curr_date = current_date_time.strftime("%B %d, %Y %H:%M:%S")        
        fp_base = f"{base_name_kinova}_curr-date={curr_date}_t-solve="
        fp_base = os.path.join(os.getcwd(), folder_name, fp_base)
        run_kinova(fp_base)


if __name__ == "__main__":
    # test_main()
    main()
