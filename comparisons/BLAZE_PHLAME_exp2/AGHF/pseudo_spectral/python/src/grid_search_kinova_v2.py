import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import time
import ipdb
import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf_pybind
from datetime import datetime
from itertools import product
import pickle
import os
import concurrent.futures


"""
Remember to run this on dondozo
export LD_LIBRARY_PATH=/usr/local/lib:/home/cesarch/installs/boost_1_82_0_install/lib:/home/cesarch/installs/pino_install/lib:/home/cesarch/installs/pino_install/lib:

"""


"""
Run Kinova grid search for the NM formulation
"""

def right_hand_side(s_value, aps, dxds, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args):
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]

def run_kinova_NM_single(x0, xf, timeout, N, s_max, ns_points, k, abs_tol, rel_tol, method_name,
    NB, fp_urdf, j_type, max_steps, folder_store):
    """
    Input:
    ======
    x0
    xf
    timeout: max time in seconds that a core has to run
    N: degree of polynomial
    s_max
    ns_points: s_points along the deformation at which we will store the coefficients
    k
    abs_tol
    rel_to
    method_name: 'cvode' or 'adams' for now
    NB
    fp_urdf: absolute path of the urdf
    j_type: joint type for pinocchio
    max_steps: maximum number evaluations of the rhs in an interation of the ode solver

    Output:
    ======
    res: dict : store the results and other run information
    """
    
    current_datetime = datetime.now()
    formatted_datetime = current_datetime.strftime("%Y-%m-%d %H:%M:%S")

    s_span = np.linspace(0, s_max, ns_points)
    # A container to avoid memory reallocations
    result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F') 
    chebnodes, D, D2 = get_chebnodes_Ds(N)
    aps = generate_line_ic(N, NB, x0, xf, D)
    extra_args = { 'print_debug': False }
    aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, NB, k, j_type)
    rhs_lam = lambda s_value, aps, dxds: right_hand_side(s_value, aps, dxds, D, D2, k, 
                                                           x0, xf, N, NB, result_ds, 
                                                           aghf_wrapper, **extra_args)
    t_ini = time.time()
    output = odeint(rhsfun=rhs_lam, tout=s_span, y0=aps, method=method_name, 
                    max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False,
                    linsolver='dense')
    time_solve = time.time() - t_ini
    sol = output.values.y

    res = {
        'x0': x0,
        'xf': xf,
        'experiment_date': formatted_datetime,
        't_solve': time_solve,
        's_span': s_span,
        'D': D,
        'D2': D2,
        'init_coeff': aps,
        'sol': sol,
        'timeout': timeout,
        'N': N,
        's_max': s_max,
        'ns_points': ns_points,
        'k': k,
        'abs_tol': abs_tol,
        'rel_tol': rel_tol,
        'method_name': method_name,
        'NB': NB,
        'j_type': j_type,
        'max_steps': max_steps,
    }
    # fn = f"t_solve:{t_solve}-N:{N}-s_max:{s_max}-k:{k}-abs_tol:{abs_tol}-rel_tol:{rel_tol}-method_name:{method_name}.pkl"
    # fp = os.path.join(folder_store, fn)
    return res

# def run_parallel(parameter_set):
def  run_with_timeout(param):
    return run_kinova_NM_single(**param)

def main():
    NB = 7
    x0 = np.array([-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -2.48810803,
                0.17484752, 5.44867024, -10.67093101, 3.74048155, -1.46462768,
                2.42287559], order='F', dtype=np.float64)[:, np.newaxis]

    xf = np.array([-4.66060394, -2.40998571, 6.21577519, 1.68012623,
                5.866344, -2.22999715, -0.14888382, -3.10241871, -0.8535074,
                -6.6003043, -1.06186214, 3.59863419, -3.54590153, 3.28717275], order='F',
                dtype=np.float64)[:, np.newaxis]
    fp_urdf = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
    max_steps = 1e8
    j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
    timeout = 120
    ns_points = int(1e6)
    folder_store = '/home/cesarch/repos/AGHF/pseudo_spectral/python/DONDOZO_STORAGE_gs_NM_kinova/'
    max_workers = 30

    # Parameters that will vary
    s_max_vec = [1e1, 1e2, 1e3, 1e5, 1e10]
    k_vec = [1e1, 1e2, 1e3, 1e5, 1e7, 1e9, 1e11]
    N_vec = [3, 4, 5, 7, 10, 11, 15, 20]
    abs_tol_vec = [1e-2, 1e-4, 1e-5, 1e-7, 1e-10, 1e-14]
    rel_tol_vec = [1e-2, 1e-4, 1e-5, 1e-7, 1e-10, 1e-14]
    method_name_vec = ['cvode', 'admo']

    # To do a test run
    # s_max_vec = [100]
    # k_vec = [1e10, 1e6, 1e3]
    # N_vec = [11]
    # abs_tol_vec = [1e-10]
    # rel_tol_vec = [1e-10]
    # method_name_vec = ['cvode']


    # make parameter sets
    parameter_sets = []
    for s_max, k, N, abs_tol, rel_tol, method_name in product(s_max_vec, k_vec, N_vec, abs_tol_vec,
                                                            rel_tol_vec, method_name_vec):
        param = {
            'x0': x0, 
            'xf': xf,
            'timeout': timeout, 
            'N': N, 
            's_max': s_max, 
            'ns_points': ns_points, 
            'k': k, 
            'abs_tol': abs_tol, 
            'rel_tol': rel_tol,
            'method_name': method_name,
            'NB': NB, 
            'fp_urdf': fp_urdf,
            'j_type': j_type,
            'max_steps': max_steps,
            'folder_store': folder_store
        }
        parameter_sets.append(param)

    print("Num cases: ", len(parameter_sets))

    with concurrent.futures.ProcessPoolExecutor(max_workers = max_workers) as executor:
        futures = []
        for param in parameter_sets:
            future = executor.submit(run_with_timeout, param)
            futures.append( (param, future ) )
        
        print("Finished submitting all tasks.")

        # wait for all tasks to coomplete
        done, not_done = concurrent.futures.wait([future for param, future in futures], timeout=timeout)

        for future in done:
            try:
                result = future.result()
                print("Didn't timeout")
                t_solve = result['t_solve']
                N = result['N']
                s_max = result['s_max']
                k = result['k']
                abs_tol = result['abs_tol']
                rel_tol = result['rel_tol']
                method_name = result['method_name']
                fn = f"t_solve:{t_solve}-N:{N}-s_max:{s_max}-k:{k}-abs_tol:{abs_tol}-rel_tol:{rel_tol}-method_name:{method_name}.pkl"
                fp = os.path.join(param['folder_store'], fn)
                with open(fp, 'wb') as handle:
                    pickle.dump(result, handle)            
                print("finished dumping")

            except concurrent.futures.TimeoutError:
                print("Unexpected timeout, this should not happen!")
        
        for future in not_done:
            # handle the timeout 
            print("timeout well handled!")
            param, _ = next(item for item in futures if item[1] == future)
            result = {
                'x0': param['x0'],
                'xf': param['xf'],
                'timeout': param['timeout'],
                'N': param['N'],
                's_max': param['s_max'],
                'ns_points': param['ns_points'],
                'k': param['k'],
                'abs_tol': param['abs_tol'],
                'rel_tol': param['rel_tol'],
                'method_name': param['method_name'],
                'NB': param['NB'],
                'fp_urdf': param['fp_urdf'],
                'j_type': param['j_type'],
                'max_steps': param['max_steps'],
                'folder_store': param['folder_store'],
                't_solve': 99999999,
            }           

            current_datetime = datetime.now()
            formatted_datetime = current_datetime.strftime("%Y-%m-%d %H:%M:%S")
            result['experiment_date'] = formatted_datetime
            t_solve = result['t_solve']
            N = result['N']
            s_max = result['s_max']
            k = result['k']
            abs_tol = result['abs_tol']
            rel_tol = result['rel_tol']
            method_name = result['method_name']
            fn = f"t_solve:{t_solve}-N:{N}-s_max:{s_max}-k:{k}-abs_tol:{abs_tol}-rel_tol:{rel_tol}-method_name:{method_name}.pkl"
            fp = os.path.join(param['folder_store'], fn)
            with open(fp, 'wb') as handle:
                pickle.dump(result, handle)            
            print("finished dumping")
        
        print("here finished? in")

    print("here finished? out")

    executor.shutdown()


if __name__ == "__main__":
    main()
    

# for s_max, k, N, abs_tol, rel_tol, method_name in product(s_max_vec, k_vec, N_vec, abs_tol_vec,
                                                        #   rel_tol_vec, method_name_vec):
    # res = run_kinova_NM_single(
    #     x0=x0,
    #     xf=xf, 
    #     timeout=timeout,
    #     N=N,
    #     s_max=s_max,
    #     ns_points=ns_points,
    #     k=k,
    #     abs_tol=abs_tol,
    #     rel_tol=abs_tol,
    #     method_name=method_name,
    #     NB=NB,
    #     fp_urdf=fp_urdf,
    #     j_type=j_type,
    #     max_steps=max_steps,
    #     folder_store=folder_store,
    # )
