from pebble import ProcessPool
from concurrent.futures import TimeoutError
from scipy.io import loadmat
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
from utils.cheb import get_resultant_trajectory
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
# import aghf_pybind
from datetime import datetime
from itertools import product
import pickle
import os
import concurrent.futures
from aghf.pde import interpolate_matrix
import aghf.aghf_pybind as aghf_pybind
from aghf.expe import extract_obstacles
from aghf.pde import generate_ic_from_q_traj
from utils.extra import save_to_pickle


"""
Remember to run this on dondozo
export LD_LIBRARY_PATH=/usr/local/lib:/home/cesarch/installs/boost_1_82_0_install/lib:/home/cesarch/installs/pino_install/lib:/home/cesarch/installs/pino_install/lib:

"""


"""
Run Kinova grid search for the NMT formulation
"""



def generate_collision_free_ps_values(interp_chebnodes):
    # interp_chebnodes: times at which we want the value of the pseudo_spectral values

    # -----------------------------------------------------------------
    # All of this was hardcoded for an specific curve hand-crafted
    X0 = np.array([0, 0.5, 0, -0.5, 0, 0, 0,   # position
                0, 0,   0, 0,    0, 0, 0],  # velocity
                order='F')[:, np.newaxis]

    XF = np.array([0, -0.5, 0, 0.5, 0, 0, 0,   # position
                0,  0,   0, 0,   0, 0, 0],  # velocity    
                order='F')[:, np.newaxis]

    N = 11
    NB = 7
    dt = 1e-3
    t = np.arange(-1, 1 + dt, dt)
    chebnodes, D, D2 = get_chebnodes_Ds(N)
    q_func, q_mat = get_q_func_q_mat(t, N)
    _, aps_stacked = generate_line_ic(N, NB, X0, XF, D)
    aps_stacked[1 : -1, 3] = np.pi / 2
    aps = aps_stacked.T.flatten()
    # -----------------------------------------------------------------

    # Now we generate a time representation of the trajectory
    result_traj_ini, q_states_ini, q_dot_states_ini = get_resultant_trajectory(aps, N, NB, X0, XF, t, q_mat)

    # Now we interpolate to get the coefficient values at the `interp_chebnodes`
    q_interp = interpolate_matrix(q_states_ini, t, interp_chebnodes.squeeze())
    qd_interp = interpolate_matrix(q_dot_states_ini, t, interp_chebnodes.squeeze())

    # We reshape the ps values that are collision free
    # ipdb.set_trace()
    aps_interp_stacked = np.hstack( (q_interp[1 : -1, :], qd_interp[1 : -1, : ]) )
    aps_interp = aps_interp_stacked.T.flatten()

    # print("err: ", np.linalg.norm(aps_interp_stacked - aps_stacked))
    # print("err vec: ", np.linalg.norm(aps - aps_interp))
    return aps_interp
    # return aps_fake

def right_hand_side(s_value, aps, dxds, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args):
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]


def run_kinova_NMT_barr_single(x0, xf, timeout, N, s_max, ns_points, k, abs_tol, rel_tol, method_name,
    NB, fp_urdf, j_type, max_steps, folder_store, obstacles, obstacleavoidance_tau):
    """
    NOTE: FOR SOME REASON I HAVE A FUNCTION WITH THE SAME NAME IN expe.py.
    Be really careful about not confusing them. This one seems to have been implemented
    with kinova in mind.
    """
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
    obstacles

    Output:
    ======
    res: dict : store the results and other run information
    """    
    current_datetime = datetime.now()
    formatted_datetime = current_datetime.strftime("%Y-%m-%d %H:%M:%S")

    # s_span = np.linspace(0, s_max, ns_points)
    # s_span = np.logspace(0, np.log10(s_max), ns_points)
    # s_span = np.concatenate( ([0], s_span ) )
    s_span = np.logspace(np.log10(1e-4), np.log10(s_max), num=ns_points)
    s_span = np.concatenate( ([0], s_span ) )
    
    # A container to avoid memory reallocations
    result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F') 
    chebnodes, D, D2 = get_chebnodes_Ds(N)

    # The next function is a bit hard-coded
    aps = generate_collision_free_ps_values(chebnodes)

    extra_args = { 'print_debug': False }
    aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)
    aghf_wrapper.set_obstacles(obstacles, obstacleavoidance_tau)

    rhs_lam = lambda s_value, aps, dxds: right_hand_side(s_value, aps, dxds, D, D2, k, 
                                                           x0, xf, N, NB, result_ds, 
                                                           aghf_wrapper, **extra_args)    

    try:
        t_ini = time.time()
        output = odeint(rhsfun=rhs_lam, tout=s_span, y0=aps, method=method_name, 
                        max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False)        
        time_solve = time.time() - t_ini
        sol = output.values.y
    except Exception as err:
        print("exception: ", err)
        sol = []
        time_solve = timeout

    # THIS DOES NOT STORE THE WORLD!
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
        'obstacles': obstacles,
        'obstacleavoidance_tau': obstacleavoidance_tau,
        'n_obstacles': obstacles.shape[0],
    }
    # fn = f"t_solve:{t_solve}-N:{N}-s_max:{s_max}-k:{k}-abs_tol:{abs_tol}-rel_tol:{rel_tol}-method_name:{method_name}.pkl"
    # fp = os.path.join(folder_store, fn)
    return res

def run_kinova_NMT_barr_single_from_armour(x0, xf, timeout, N, s_max, ns_points, k, abs_tol, rel_tol, 
                                           method_name, NB, fp_urdf, j_type, max_steps,
                                           folder_store, obstacles, obstacleavoidance_tau,
                                           q_armour, scenario_name):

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
    obstacles

    Output:
    ======
    res: dict : store the results and other run information
    """    
    print("scenario number: ", scenario_name)
    current_datetime = datetime.now()
    formatted_datetime = current_datetime.strftime("%Y-%m-%d %H:%M:%S")

    # s_span = np.linspace(0, s_max, ns_points)
    # s_span = np.logspace(0, np.log10(s_max), ns_points)
    # s_span = np.concatenate( ([0], s_span ) )
    s_span = np.logspace(np.log10(1e-4), np.log10(s_max), num=ns_points)
    s_span = np.concatenate( ([0], s_span ) )
    
    # A container to avoid memory reallocations
    result_ds = np.zeros((N+1, 2*NB), dtype=np.double, order='F') 
    chebnodes, D, D2 = get_chebnodes_Ds(N)

    # The next function is a bit hard-coded
    # aps = generate_collision_free_ps_values(chebnodes)
    # q_armour
    # generate_ic_from_q_traj
    _, _, aps, _, _ = generate_ic_from_q_traj(q_armour, chebnodes, D)

    extra_args = { 'print_debug': False }
    aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)
    aghf_wrapper.set_obstacles(obstacles, obstacleavoidance_tau)

    rhs_lam = lambda s_value, aps, dxds: right_hand_side(s_value, aps, dxds, D, D2, k, 
                                                           x0, xf, N, NB, result_ds, 
                                                           aghf_wrapper, **extra_args)
    

    try:
        t_ini = time.time()
        output = odeint(rhsfun=rhs_lam, tout=s_span, y0=aps, method=method_name, 
                        max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False)
        time_solve = time.time() - t_ini
        sol = output.values.y
    except Exception as err:
        print("exception: ", err)
        sol = []
        time_solve = timeout

    # THIS DOES NOT STORE THE WORLD!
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
        'obstacles': obstacles,
        'obstacleavoidance_tau': obstacleavoidance_tau,
        'n_obstacles': obstacles.shape[0],
        'scenario_name': scenario_name,
    }
    # fn = f"t_solve:{t_solve}-N:{N}-s_max:{s_max}-k:{k}-abs_tol:{abs_tol}-rel_tol:{rel_tol}-method_name:{method_name}.pkl"
    # fp = os.path.join(folder_store, fn)
    return res


def create_callback(param):
    def task_done(future):
        try:
            result = future.result() # blocks until results are ready
            # print("Didn't timeout")
        except TimeoutError as error:
            print("TIMEOUT!!!!!!!!!")
            # print("Function took longer than %d seconds" % error.args[1])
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
        except Exception as error:
            print("Function raised %s" % error)
            print(error.traceback)  # traceback of the function
            raise Exception

        t_solve = result['t_solve']
        N = result['N']
        s_max = result['s_max']
        k = result['k']
        abs_tol = result['abs_tol']
        rel_tol = result['rel_tol']
        method_name = result['method_name']

        current_datetime = datetime.now()
        formatted_datetime = current_datetime.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3] 
        formatted_datetime.replace('-', '_').replace(':', '_').replace(' ', '|')
        fn = f"t_solve:{t_solve}-N:{N}-s_max:{s_max}-k:{k}-abs_tol:{abs_tol}-rel_tol:{rel_tol}-method_name:{method_name}-datetime:{formatted_datetime}.pkl"
        fp = os.path.join(param['folder_store'], fn)

        if os.path.exists(fp):
            print("path exists!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")

        with open(fp, 'wb') as handle:
            pickle.dump(result, handle)            
        # print("finished dumping")

    return task_done


def run_main_from_parameter_sets_parallel_all(folder_scenarios, max_steps, j_type, fp_urdf,
             timeout, ns_points, max_workers, folder_store, NB, mini_parameter_sets, idx_scenarios,
             num_obstacles=1):

    parameter_sets = []
    for n_scenario in idx_scenarios:
        fn_world = f"world_{n_scenario}.mat"
        fn_trail = f"trail_{n_scenario}.mat"
        fp_world = os.path.join(folder_scenarios, fn_world)
        fp_trail = os.path.join(folder_scenarios, fn_trail)
        scenario_name = fn_world[: - 4]
        data_world = loadmat(fp_world)
        data_trail = loadmat(fp_trail)

        q_start = data_trail['q'][0, :].reshape(NB, 1)
        qd_start = data_trail['q_d'][0, :].reshape(NB, 1)
        q_end = data_trail['q'][-1, :].reshape(NB, 1)
        qd_end = data_trail['q_d'][-1, :].reshape(NB, 1)

        q_armour = data_trail['q']

        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')    
        obstacles = extract_obstacles(data_world, None) # extracts all the obstacles
        obstacles = obstacles[: num_obstacles, :]#[np.newaxis, :]
        
        for mini_param in mini_parameter_sets:

            param = {
                'x0': x0, 
                'xf': xf,
                'timeout': timeout, 
                'N': mini_param['N'], 
                's_max': mini_param['s_max'], 
                'ns_points': ns_points, 
                'k': mini_param['k'], 
                'abs_tol': mini_param['abs_tol'], 
                'rel_tol': mini_param['rel_tol'],
                'method_name': mini_param['method_name'],
                'NB': NB, 
                'fp_urdf': fp_urdf,
                'j_type': j_type,
                'max_steps': max_steps,
                'folder_store': folder_store,
                'obstacles': obstacles,
                'obstacleavoidance_tau': mini_param['obstacle_avoidance_tau'],
                'q_armour': q_armour,
                'scenario_name': scenario_name,
            }
            parameter_sets.append(param)
    
    print("total number of parameters: ", len(parameter_sets))

    print("Num cases: ", len(parameter_sets))
    with ProcessPool(max_workers=max_workers, max_tasks=1) as pool:
        for ii, param in enumerate(parameter_sets):
            future = pool.schedule(run_kinova_NMT_barr_single_from_armour, kwargs=param, timeout=timeout)
            callback = create_callback(param)
            future.add_done_callback(callback)


def run_main_from_parameter_sets(folder_scenarios, n_scenario, max_steps, j_type, fp_urdf,
             timeout, ns_points, max_workers, folder_store, NB, mini_parameter_sets):
    
    fn_world = f"world_{n_scenario}.mat"
    fn_trail = f"trail_{n_scenario}.mat"
    fp_world = os.path.join(folder_scenarios, fn_world)
    fp_trail = os.path.join(folder_scenarios, fn_trail)
    scenario_name = fn_world[: - 4]
    data_world = loadmat(fp_world)
    data_trail = loadmat(fp_trail)
    q_start = data_trail['q'][0, :].reshape(NB, 1)
    qd_start = data_trail['q_d'][0, :].reshape(NB, 1)
    q_armour = data_trail['q']
    x0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( qd_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')    
    obstacles = extract_obstacles(data_world, None) # extracts all the obstacles

    parameter_sets = []
    for mini_param in mini_parameter_sets:

        param = {
            'x0': x0, 
            'xf': xf,
            'timeout': timeout, 
            'N': mini_param['N'], 
            's_max': mini_param['s_max'], 
            'ns_points': ns_points, 
            'k': mini_param['k'], 
            'abs_tol': mini_param['abs_tol'], 
            'rel_tol': mini_param['rel_tol'],
            'method_name': mini_param['method_name'],
            'NB': NB, 
            'fp_urdf': fp_urdf,
            'j_type': j_type,
            'max_steps': max_steps,
            'folder_store': folder_store,
            'obstacles': obstacles,
            'obstacleavoidance_tau': mini_param['obstacle_avoidance_tau'],
            'q_armour': q_armour,
            'scenario_name': scenario_name,
        }
        parameter_sets.append(param)

    print("Num cases: ", len(parameter_sets))
    print("Num obstacles: ", obstacles.shape)
    print("world: ", fn_world)

    with ProcessPool(max_workers=max_workers, max_tasks=1) as pool:
        for ii, param in enumerate(parameter_sets):
            future = pool.schedule(run_kinova_NMT_barr_single_from_armour, kwargs=param, timeout=timeout)
            callback = create_callback(param)
            future.add_done_callback(callback)


def run_main(folder_scenarios, n_scenario, obstacle_avoidance_tau_vec, max_steps, j_type, fp_urdf,
             timeout, ns_points, max_workers, folder_store, s_max_vec, k_vec, N_vec, abs_tol_vec,
             rel_tol_vec, method_name_vec, NB):
    
    fn_world = f"world_{n_scenario}.mat"
    fn_trail = f"trail_{n_scenario}.mat"
    fp_world = os.path.join(folder_scenarios, fn_world)
    fp_trail = os.path.join(folder_scenarios, fn_trail)
    scenario_name = fn_world[: - 4]
    data_world = loadmat(fp_world)
    data_trail = loadmat(fp_trail)
    q_start = data_trail['q'][0, :].reshape(NB, 1)
    qd_start = data_trail['q_d'][0, :].reshape(NB, 1)
    q_armour = data_trail['q']
    x0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( qd_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')    
    obstacles = extract_obstacles(data_world, None) # extracts all the obstacles

    parameter_sets = []
    for s_max, k, N, abs_tol, rel_tol, method_name, obstacle_avoidance_tau \
        in product(s_max_vec, k_vec, N_vec, abs_tol_vec, rel_tol_vec, 
                   method_name_vec, obstacle_avoidance_tau_vec):
        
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
            'folder_store': folder_store,
            'obstacles': obstacles,
            'obstacleavoidance_tau': obstacle_avoidance_tau,
            'q_armour': q_armour,
            'scenario_name': scenario_name,
        }
        parameter_sets.append(param)

    print("Num cases: ", len(parameter_sets))
    print("Num obstacles: ", obstacles.shape)
    print("world: ", fn_world)

    with ProcessPool(max_workers=max_workers, max_tasks=1) as pool:
        for ii, param in enumerate(parameter_sets):
            future = pool.schedule(run_kinova_NMT_barr_single_from_armour, kwargs=param, timeout=timeout)
            callback = create_callback(param)
            future.add_done_callback(callback)

def main():

    # Just for a test
    # N = 11
    # chebnodes, D, D2 = get_chebnodes_Ds(N)
    # generate_collision_free_ps_values(chebnodes)

    
    x0 = np.array([0, 0.5, 0, -0.5, 0, 0, 0,   # position
                0, 0,   0, 0,    0, 0, 0],  # velocity
                order='F')[:, np.newaxis]

    xf = np.array([0, -0.5, 0, 0.5, 0, 0, 0,   # position
                0,  0,   0, 0,   0, 0, 0],  # velocity
                order='F')[:, np.newaxis]
    obstacleavoidance_tau = 1e-2
    obstacles = np.array([[-0.12986, -0.02849, 0.828, 0.05]], order='F')
    NB = 7
    fp_urdf = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
    max_steps = 1e8
    j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

    timeout = 10000 # CHANGE THIS

    ns_points = int(1e3)
    folder_store = '/home/cesarch/repos/AGHF/pseudo_spectral/python/gs_kinova_NMT_barr/'
    # folder_store = '/home/cesarch/repos/AGHF/pseudo_spectral/python/single_run_kinova_NMT_barr/'
    max_workers = 25

    s_max_vec = [1e-2, 1e-1, 1, 10, 100]
    k_vec = [1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9]
    N_vec = [3, 5, 7, 11, 13]
    abs_tol_vec = [1e-10, 1e-6]
    rel_tol_vec = [1e-10, 1e-6]
    method_name_vec = ['cvode']

    # s_max_vec = [100]
    # k_vec = [1e4]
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
            'folder_store': folder_store,
            'obstacles': obstacles,
            'obstacleavoidance_tau': obstacleavoidance_tau,
        }
    # run_kinova_NMT_barr_single(x0, xf, timeout, N, s_max, ns_points, k, abs_tol, rel_tol, method_name,
    # NB, fp_urdf, j_type, max_steps, folder_store, obstacles, obstacleavoidance_tau)
        parameter_sets.append(param)

    print("Num cases: ", len(parameter_sets))

    # run_kinova_NMT_barr_single(**param)

    with ProcessPool(max_workers=max_workers, max_tasks=1) as pool:
        for ii, param in enumerate(parameter_sets):
            future = pool.schedule(run_kinova_NMT_barr_single, kwargs=param, timeout=timeout)
            callback = create_callback(param)
            future.add_done_callback(callback)



if __name__ == "__main__":
    pass
    # main()