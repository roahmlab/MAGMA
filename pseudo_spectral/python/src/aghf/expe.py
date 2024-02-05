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
from aghf.pde import right_hand_side_scikits
from utils.extra import save_to_pickle
from utils.extra import load_from_pickle
from utils.cheb import get_expanded_trajectory
from utils.cheb import get_q_qd_qdd
from aghf.fwd_simulation import extract_point_control
from aghf.pde import generate_ic_from_q_traj


# Code related to running experiments using the PS-AGHF code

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

def run_main_from_parameter_sets_swingup_parallel_all(max_steps, j_type, fp_urdf, timeout, ns_points,
                                                       max_workers, folder_store, NB, mini_parameter_sets):
    parameter_sets = []
    x0 = np.zeros(shape=(2*NB, 1)).astype(dtype=np.double, order='F')
    x0[0, 0] = -np.pi / 2
    xf = np.zeros(shape=(2*NB, 1)).astype(dtype=np.double, order='F')
    xf[0, 0] = np.pi / 2

    for mini_param in mini_parameter_sets:
        N = mini_param['N']
        n_links = mini_param['n_links']
        _, D, _ = get_chebnodes_Ds(N)
        aps, _ = generate_line_ic(N, n_links, x0, xf, D)        
        param = {
            'aps': aps,
            'x0': x0, 
            'xf': xf,
            'N': N,
            's_max': mini_param['s_max'], 
            'k': mini_param['k'], 
            'abs_tol': mini_param['abs_tol'], 
            'rel_tol': mini_param['rel_tol'],
            'method_name': mini_param['method_name'],
            'NB': NB, 
            'fp_urdf': fp_urdf,
            'j_type': j_type,
            'max_steps': max_steps,
            'ns_points': ns_points,
            'folder_store': folder_store,
            'timeout': timeout,
        }
        parameter_sets.append(param)    
    print("total number of parameters: ", len(parameter_sets))
    with ProcessPool(max_workers=max_workers, max_tasks=1) as pool:
        for ii, param in enumerate(parameter_sets):
            future = pool.schedule(run_kinova_NMT_barr_single, kwargs=param, timeout=timeout)
            callback = create_callback(param)
            future.add_done_callback(callback)


def run_kinova_NMT_barr_single(aps, x0, xf, N, s_max, k, abs_tol, rel_tol, method_name,
    NB, fp_urdf, j_type, max_steps, obstacles=None, obstacleavoidance_tau=None, 
    state_limits_lower=None, state_limits_upper=None, stateLimits_tau=None,
    print_debug=False, ns_points=3, folder_store=None, timeout=None):
    
    """
    The name is a misnomer, it will run with any urdf.
    Input:
    ======
    aps: the initial coefficients corresponding to an initial trajectory generated elsewhere
        ( (2*NB * (N-1)); N: number of nodes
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
    res: dict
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

    extra_args = { 'print_debug': False }
    aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)

    if obstacles is not None:
        aghf_wrapper.set_obstacles(obstacles, obstacleavoidance_tau)
    
    if state_limits_lower is not None:
        aghf_wrapper.set_state_limits(state_limits_lower, state_limits_upper, stateLimits_tau)

    rhs_lam = lambda s_value, aps_, dxds: right_hand_side_scikits(s_value, aps_, dxds, D, D2, k, 
        x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)

    # run the integrator
    t_ini = time.time()
    output = odeint(rhsfun=rhs_lam, tout=s_span, y0=aps, method=method_name, 
                    max_steps=max_steps, atol=abs_tol, rtol=rel_tol, old_api=False)        
    time_solve = time.time() - t_ini

    # get the solution
    sol = output.values.y

    # ipdb.set_trace()

    # ipdb.set_trace()
    # compute cout for the solution
    sol_coeff = sol[-1, :].squeeze().astype(dtype=np.double, order='F')
    cout_fin = rhs_pde_pino_cpp(0, sol_coeff, D, D2, k, x0, xf, N, NB, 
        result_ds, aghf_wrapper, **extra_args)

    # compute cout for the initial solution
    ini_coeff = sol[0, :].squeeze().astype(dtype=np.double, order='F')
    cout_ini = rhs_pde_pino_cpp(0, ini_coeff, D, D2, k, x0, xf, N, NB, 
        result_ds, aghf_wrapper, **extra_args)

    # compute difference between xp2 and dxp1, does not multiply by k
    aps_helper = np.reshape(sol_coeff, (N-1, NB * 2), 'F')
    x = np.vstack([xf.T, aps_helper, x0.T])
    dx = np.dot(D, x)
    ddx = np.dot(D2, x)
    n_elem = x.shape[1] // 2
    # for velocities
    xp2 = x[:, n_elem : ]
    dx_p1 = dx[:, :n_elem]
    # for accelerations
    dx_p2 = dx[:, n_elem : ]
    ddx_p1 = ddx[ :, : n_elem]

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
        'norm_cout_ini': np.linalg.norm(cout_ini),
        'norm_cout_fin': np.linalg.norm(cout_fin),
        'norm_dif_velocities': np.linalg.norm(xp2 - dx_p1),
        'norm_dif_accel': np.linalg.norm(dx_p2 - ddx_p1),
        'folder_store': folder_store,
    }

    return res

def extract_obstacles(world_data, num_obstacles):
    obstacles_array = world_data['obstacles_array']
    obstacles = np.zeros((obstacles_array.shape[1], 4))
    for i in range(obstacles_array.shape[1]):
        obstacles[i, :3] = obstacles_array[0, i][:, 0] # center
        # choose the smallest generator as radius    
        obstacles[i, -1] = np.min(np.diag(obstacles_array[0, i][:, 1:]))
    
    if num_obstacles is None:
        return obstacles
    elif (num_obstacles <= obstacles_array.shape[1]):
        return obstacles[ : num_obstacles, :]
    else:
        return obstacles

def run_scenario(fp_mat, k, s_max, N, NB, abs_tol, rel_tol, method_name,
    fp_urdf, j_type, max_steps, obstacles=None, obstacleavoidance_tau=None, 
    state_limits_lower=None, state_limits_upper=None, stateLimits_tau=None,
    print_debug=False, ns_points=3):

    data = loadmat(fp_mat)
    q_start = data['start'] # (7, 1)
    qd_start = data['goal']
    x0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( qd_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')
    chebnodes, D, D2 = get_chebnodes_Ds(N)
    aps, aps_stacked = generate_line_ic(N, NB, x0, xf, D)

    res = run_kinova_NMT_barr_single(aps, x0, xf, N, s_max, k, abs_tol, rel_tol, method_name,
        NB, fp_urdf, j_type, max_steps, obstacles, obstacleavoidance_tau, 
    state_limits_lower, state_limits_upper, stateLimits_tau,
    print_debug, ns_points)

    return res

def run_scenario_obstacle(fp_world, fp_trail, k, s_max, N, NB, abs_tol, rel_tol, method_name,
                                        fp_urdf, j_type, max_steps, num_obstacles, obstacle_avoidance_tau,
                                        state_limits_lower, state_limits_upper, state_limits_tau, 
                                        print_debug, ns_points):
    data_world = loadmat(fp_world)
    data_trail = loadmat(fp_trail)
    q_start = data_trail['q'][0, :].reshape(7, 1)
    qd_start = data_trail['q_d'][0, :].reshape(7, 1)
    # THIS X0 AND XF ARE WRONG
    # THIS X0 AND XF ARE WRONG
    # THIS X0 AND XF ARE WRONG
    # THIS X0 AND XF ARE WRONG
    q = data_trail['q']
    x0 = np.concatenate( ( q_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( qd_start, np.zeros(shape=(NB, 1)) ) ).astype(dtype=np.double, order='F')
    chebnodes, D, D2 = get_chebnodes_Ds(N)
    _, _, aps, _, _ = generate_ic_from_q_traj(q, chebnodes, D)

    
    obstacles = extract_obstacles(data_world, num_obstacles)

    res = run_kinova_NMT_barr_single(aps, x0, xf, N, s_max, k, abs_tol, rel_tol, method_name, NB,
                                         fp_urdf, j_type, max_steps, obstacles, obstacle_avoidance_tau,
                                         state_limits_lower, state_limits_upper, state_limits_tau,
                                         print_debug, ns_points)
    return res

def run_all_scenarios_obstacles(folder_scenarios, k, s_max, N, NB, abs_tol, rel_tol, method_name,
                                fp_urdf, j_type, max_steps, n_runs, folder_store,
                                obstacle_avoidance_tau, state_limits_lower=None, state_limits_upper=None,
                                state_limits_tau=None, print_debug=False, ns_points=3, num_obstacles=None):
    # num_obstacles = None : means to use all the obstacles

    # this is hard-coded, based on how the data was generated
    n_worlds = len([f for f in os.listdir(folder_scenarios) if f.startswith("world")])
    
    count_scenarios = 0
    for ii in range(n_worlds):
        print(f"scenarios: {count_scenarios} / {n_worlds}")
        fn_world = f"world_{ii}.mat"
        fn_trail = f"trail_{ii}.mat"
        scenario_name = fn_world[: - 4]
        fp_world = os.path.join(folder_scenarios, fn_world)
        fp_trail = os.path.join(folder_scenarios, fn_trail)
        curr_res = [] # contains all result for a single run
        for ii in range(n_runs):
            res = run_scenario_obstacle(fp_world, fp_trail, k, s_max, N, NB, abs_tol, rel_tol, method_name,
                                        fp_urdf, j_type, max_steps, num_obstacles, obstacle_avoidance_tau,
                                        state_limits_lower, state_limits_upper, state_limits_tau, 
                                        print_debug, ns_points)
            res['scenario_name'] = scenario_name
            norm_cout_fin = res['norm_cout_fin']
            norm_dif_velocities = res['norm_dif_velocities']
            norm_dif_accel = res['norm_dif_accel']
            t_solve = res['t_solve']
            log_str = f"Scenario: {fn_world} , Run: {ii+1} / {n_runs} , norm(cout)={norm_cout_fin}, norm_dif_velocities={norm_dif_velocities}, norm_dif_accel={norm_dif_accel}, t_solve={t_solve}"
            print(log_str)                
            curr_res.append(res)

        # Store results for this scenario
        fn_store = scenario_name + f"_k={k}_smax={s_max}_N={N}_t-solve={t_solve}_n-obstacles={num_obstacles}.pkl"
        fp_store = os.path.join(folder_store, fn_store)
        save_to_pickle(curr_res, fp_store)
        count_scenarios += 1            


def run_all_scenarios(folder_scenarios, k, s_max, N, NB, abs_tol, rel_tol, method_name,
    fp_urdf, j_type, max_steps, n_runs, folder_store, obstacles=None, obstacleavoidance_tau=None, 
    state_limits_lower=None, state_limits_upper=None, stateLimits_tau=None,
    print_debug=False, ns_points=3):

    # n_runs: number of runs per scenario

    # files = os.listdir(folder_scenarios)
    files = [f for f in os.listdir(folder_scenarios) if f.startswith("world")]

    count_scenarios = 0
    for fn in files:
        print(f"scenarios: {count_scenarios} / {len(files)}")
        fp_mat = os.path.join(folder_scenarios, fn)
        curr_res = [] # contains all results for a single run
        for ii in range(n_runs):
            res = run_scenario(fp_mat, k, s_max, N, NB, abs_tol, rel_tol, method_name,
                fp_urdf, j_type, max_steps, obstacles, obstacleavoidance_tau, 
                state_limits_lower, state_limits_upper, stateLimits_tau, print_debug, ns_points)
            res['scenario_name'] = fn[:-4]
            norm_cout_fin = res['norm_cout_fin']
            norm_dif_velocities = res['norm_dif_velocities']
            norm_dif_accel = res['norm_dif_accel']
            t_solve = res['t_solve']
            log_str = f"Scenario: {fn} , Run: {ii+1} / {n_runs} , norm(cout)={norm_cout_fin}, norm_dif_velocities={norm_dif_velocities}, norm_dif_accel={norm_dif_accel}, t_solve={t_solve}"
            print(log_str)                
            curr_res.append(res)

        # Store results for this scenario
        fn_store = fn[:-4] + f"_k={k}_smax={s_max}_N={N}_t-solve={t_solve}.pkl"
        fp_store = os.path.join(folder_store, fn_store)
        save_to_pickle(curr_res, fp_store)
        count_scenarios += 1

def get_average_control_U_real(aps, N, NB, x0, xf, t, q_mat, D, model, dt, D2):
    """
    THIS FUNCTION IS WRONG
    THE EXTRACT CONTROL FUNCTIONS IS WRONG
    USE THE MATLAB IMPLEMENTATION THAT WE KNOW IS CORRECDT
    !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    """
    p, pd, pdd = get_q_qd_qdd(aps, N, NB, x0, xf, t, q_mat, D, D2)
    # tau = pin.rnea(model, data, q, qd, qdd)
    ipdb.set_trace()
    aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')
    x = np.vstack([xf.T, aps_helper, x0.T])
    dx = np.dot(D, x)
    X_t, Xd_t = get_expanded_trajectory(x, dx, N, NB, t, q_mat)
    U_real = np.zeros((NB, X_t.shape[1]))
    U_all = np.zeros((2*NB, X_t.shape[1]))

    print("Started extracting controls")
    for ii in range(X_t.shape[1]):
        curr_x = X_t[:, ii] 
        curr_xd = Xd_t[:, ii]
        u_all, u_real = extract_point_control(curr_x, curr_xd, model)
        U_real[:, ii] = u_real
        U_all[:, ii] = u_all
    
    U_real_norm = np.sum(U_real * U_real, axis=0)
    # riemman sum to integrate
    avg_control = dt * np.sum(U_real_norm)
    return avg_control, U_real
    # integrate t, U_real


def analyze_scenario_result(fp_scenario, fp_urdf):
    # Load scenario(loads a pickle)
    # Loads a single run of the scenario (first element from the list)
    # For each trajectory along the integration computes \int || u || ^2 dt 
    # Make a plot of the average control along the solution(along s_span)

    scenario_results = load_from_pickle(fp_scenario)
    # we run for the same scenario multiple times
    res = scenario_results[0]

    # We extract the required data from th is run
    x0 = res['x0']
    xf = res['xf']
    t_solve = res['t_solve']
    s_span = res['s_span']
    D = res['D']
    D2 = res['D2']
    norm_cout_ini = res['norm_cout_ini']
    norm_cout_fin = res['norm_cout_fin']
    norm_dif_velocities = res['norm_dif_velocities']
    norm_dif_accel = res['norm_dif_accel']
    NB = res['NB']
    sol = res['sol']
    N = res['N']

    # ipdb.set_trace()

    # Parameters for control extraction
    dt = 1e-2
    num_points = int((2 / dt) + 1) 
    t = np.linspace(-1, 1, num_points)
    q_func, q_mat = get_q_func_q_mat(t, N)

    # load model
    model = pin.buildModelFromUrdf(fp_urdf)

    n_solutions  = sol.shape[0]
    avg_control_vec = np.zeros(shape=(n_solutions))
    for ii in range(n_solutions):
        curr_aps = sol[ii, :].squeeze().astype(dtype=np.double, order='F')
        avg_control_vec[ii], _ = \
            get_average_control_U_real(curr_aps, N, NB, x0, xf, t, q_mat, D, model, dt, D2)

    # get the control fot the final time
    last_aps = sol[-1, :].squeeze().astype(dtype=np.double, order='F')
    _, last_U_real = get_average_control_U_real(last_aps, N, NB, x0, xf, t, q_mat, D, model, dt)

    return s_span, avg_control_vec, last_U_real, t
    



    # res = {
    #     'x0': x0,
    #     'xf': xf,
    #     'experiment_date': formatted_datetime,
    #     't_solve': time_solve,
    #     's_span': s_span,
    #     'D': D,
    #     'D2': D2,
    #     'init_coeff': aps,
    #     'sol': sol,
    #     'N': N,
    #     's_max': s_max,
    #     'ns_points': ns_points,
    #     'k': k,
    #     'abs_tol': abs_tol,
    #     'rel_tol': rel_tol,
    #     'method_name': method_name,
    #     'NB': NB,
    #     'j_type': j_type,
    #     'max_steps': max_steps,
    #     'norm_cout_ini': np.linalg.norm(cout_ini),
    #     'norm_cout_fin': np.linalg.norm(cout_fin),
    #     'norm_dif_velocities': np.linalg.norm(xp2 - dx_p1),
    #     'norm_dif_accel': np.linalg.norm(dx_p2 - ddx_p1),
    # }    


# s_max = 100;
# K = 1e10;
# N = 4;