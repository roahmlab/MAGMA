# Run each result 10 times and create mean solve times and variance
# Also manually compare the results with the one from the grid search

import pandas as pd
import os
import numpy as np
import ipdb
import multiprocessing as mp


from ps_aghf.comparison import custom_run_aghf


base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/RSS_PHLAME2_scenarios"
folder_name = "pendulum_from_aghf_soln"
fp_folder_scenarios = os.path.join(base_dir, rel_path_scenarios, folder_name)


N_to_fp_pkl = {
    1: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737570142085899520_928328e0-d3bb-47a4-98f0-87b6d39fbc22.pkl",
    2: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737571441999440384_f6b9beb4-c1d8-4896-bb89-2401880a1e15.pkl",
    3: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737572137399113216_19a24adc-47c1-4a40-8859-5ff2d1b2e072.pkl",
    4: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737573102734080512_e175414e-d0d5-4f2c-af81-3af497480484.pkl",
    5: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737574055115816960_a0534ad5-5e92-436c-a606-707bc49bb965.pkl",
}

N_to_scenario_name = { 
 1: 'pendulum_scenario_from_aghf_soln_p=5_N=1',
 2: 'pendulum_scenario_from_aghf_soln_p=7_N=2',
 3: 'pendulum_scenario_from_aghf_soln_p=5_N=3',
 4: 'pendulum_scenario_from_aghf_soln_p=5_N=4',
 5: 'pendulum_scenario_from_aghf_soln_p=5_N=5',
}

N_links = [1, 2, 3, 4, 5]
N_to_fp_urdf = {ii: os.path.join(base_dir, "ps_aghf/urdfs/pendulums/", f"pen-{ii}.urdf") for ii in range(1, 6)}
N_to_t_solve_list = {ii: [] for ii in range(1, 6)}
n_repeats = 10

for N in N_links:
    # Test for the 5 link pendulum, t_solve should be ~0.1s
    data = pd.read_pickle(N_to_fp_pkl[N])
    
    cons_flag = data.pset.cons_flag
    k_cons = [
        data.pset.k_cons_obs if cons_flag[0] == 1 else None,
        data.pset.k_cons_state if cons_flag[1] == 1 else None,
        data.pset.k_cons_input if cons_flag[2] == 1 else None,
        data.pset.k_cons_input_endpoint if cons_flag[3] == 1 else None,
        None, # will need to modify for contact constraints and traj tracking
        None, 
    ]
    c_cons = [
        data.pset.c_cons_obs if cons_flag[0] == 1 else None,
        data.pset.c_cons_state if cons_flag[1] == 1 else None,
        data.pset.c_cons_input if cons_flag[2] == 1 else None,
        data.pset.c_cons_input_endpoint if cons_flag[3] == 1 else None,
        None, # will need to modify for contact constraints and traj tracking
        None,
    ]

    param_dict = {
        'k_p': 10,
        'k_v': 10,
        'p': data.pset.p,
        's_max': data.pset.s_max,
        'k': data.pset.k,
        'scenario_name': N_to_scenario_name[N],
        'N': data.pset.N,
        'k_cons': k_cons,
        "c_cons": c_cons,
        "time_scaling": 1.0,
    }
    
    abs_tol = 1e-4
    rel_tol = 1e-4
    dt_fwd = 1e-2
    th_fwd = 0.05
    t_total = 2.0
    ns_points = 10
    method_name = "cvode"
    max_steps = int(1e8)
    timeout = 10
    method_int = "BDF"
    
    fp_folder_base = "/mnt/ws-frb/projects/PHLAME/RSS_timing_1_23/pendulum_exp1_aghf"
    
    fp_urdf = N_to_fp_urdf[N]
    
    fn_folder = f"pendulum_N={N}"
    j_type = data.pset.j_type
    force_s_max = True
    skip_ph1 = True
    
    t_solve_temp = custom_run_aghf(param_dict=param_dict, abs_tol=abs_tol, rel_tol=rel_tol, dt_fwd=dt_fwd, 
                    th_fwd=th_fwd, t_total=t_total, ns_points=ns_points, method_name=method_name, 
                    max_steps=max_steps, timeout=timeout, method_int=method_int, 
                    fp_folder_base=fp_folder_base, fp_folder_scenarios=fp_folder_scenarios, 
                    fn_folder=fn_folder, fp_urdf=fp_urdf, j_type=j_type, N_to_fp_urdf=N_to_fp_urdf, 
                    force_s_max=force_s_max, skip_ph1=True)
    # ipdb.set_trace()

    for _ in range(n_repeats):
        kwargs = {
            "param_dict": param_dict,
            "abs_tol": abs_tol,
            "rel_tol": rel_tol,
            "dt_fwd": dt_fwd,
            "th_fwd": th_fwd,
            "t_total": t_total,
            "ns_points": ns_points,
            "method_name": method_name,
            "max_steps": max_steps,
            "timeout": timeout,
            "method_int": method_int,
            "fp_folder_base": fp_folder_base,
            "fp_folder_scenarios": fp_folder_scenarios,
            "fn_folder": fn_folder,
            "fp_urdf": fp_urdf,
            "j_type": j_type,
            "N_to_fp_urdf": N_to_fp_urdf,
            "force_s_max": force_s_max,
            "skip_ph1": True,
        }
        
        def worker_function(queue, **kwargs):
            result = custom_run_aghf(**kwargs)  # Call your function with kwargs
            queue.put(result)  # Put the result into the queue

        # Create a Queue to capture the result
        result_queue = mp.Queue()

        # Create and start the process
        p = mp.Process(target=worker_function, args=(result_queue,), kwargs=kwargs)
        p.start()
        p.join()

        # Retrieve the result
        result = result_queue.get()
        # ipdb.set_trace()
        
        N_to_t_solve_list[N].append(result)
        # custom_run_aghf(param_dict=param_dict, abs_tol=abs_tol, rel_tol=rel_tol, dt_fwd=dt_fwd, 
        #                 th_fwd=th_fwd, t_total=t_total, ns_points=ns_points, method_name=method_name, 
        #                 max_steps=max_steps, timeout=timeout, method_int=method_int, 
        #                 fp_folder_base=fp_folder_base, fp_folder_scenarios=fp_folder_scenarios, 
        #                 fn_folder=fn_folder, fp_urdf=fp_urdf, j_type=j_type, N_to_fp_urdf=N_to_fp_urdf, 
        #                 force_s_max=force_s_max, skip_ph1=True)
    # ipdb.set_trace()
for N, t_solve_list in N_to_t_solve_list.items():
    vec = np.array(t_solve_list)
    print(f"N: {N}: avg t solve: {np.mean(vec)} \t std t solve {np.std(vec)}")