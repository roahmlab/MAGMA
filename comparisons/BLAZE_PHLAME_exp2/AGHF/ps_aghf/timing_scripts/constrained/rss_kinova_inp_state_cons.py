# Generate the mat file that has q_traj, qd_traj, qdd_traj that will be used by croco and aligator for comparisons
# Time the solution of aghf
# Plots action functional along the way


import pandas as pd
import os
import numpy as np
import ipdb
import multiprocessing as mp


from ps_aghf.comparison import custom_run_aghf

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/RSS_PHLAME2_scenarios"
folder_name = "kinova_from_aghf_soln_EXP1"
fp_folder_scenarios = os.path.join(base_dir, rel_path_scenarios, folder_name)

N_to_fp_pkl = {
    7: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_21/paper_parallel_kinova_ph2_min_acc/name=1737568372802315008_aa2a383b-4afa-4f6b-b09b-a4c6ec18fae4.pkl",
}

N_to_scenario_name = {
    7: "kinova_scenario_from_aghf_soln_p=9_N=7_kinova_no_obs_scene_1",
}

t_ini = -1
t_fin = 1
dt = 1e-2

N_links = [7]
N_to_fp_urdf = {7: os.path.join(base_dir, "ps_aghf/urdfs/kinova-gen3/kinova.urdf") }
n_repeats = 10
t_solve_list = []
fp_folder_base = "/mnt/ws-frb/projects/PHLAME/RSS_timing_1_23/kinova_exp1_aghf"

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
        None
    ]
    c_cons = [
        data.pset.c_cons_obs if cons_flag[0] == 1 else None,
        data.pset.c_cons_state if cons_flag[1] == 1 else None,
        data.pset.c_cons_input if cons_flag[2] == 1 else None,
        data.pset.c_cons_input_endpoint if cons_flag[3] == 1 else None,
        None, # will need to modify for contact constraints and traj tracking
        None,
        None
    ]

    param_dict = {
        'k_p': 100.0,
        'k_v': 100.0,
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
    timeout = 100
    method_int = "BDF"
    
    
    fp_urdf = N_to_fp_urdf[N]
    j_type = data.pset.j_type
    force_s_max = True
    skip_ph1 = True
    fn_folder = "only"

    t_solve_temp = custom_run_aghf(param_dict=param_dict, abs_tol=abs_tol, rel_tol=rel_tol, dt_fwd=dt_fwd, 
                    th_fwd=th_fwd, t_total=t_total, ns_points=ns_points, method_name=method_name, 
                    max_steps=max_steps, timeout=timeout, method_int=method_int, 
                    fp_folder_base=fp_folder_base, fp_folder_scenarios=fp_folder_scenarios, 
                    fn_folder=fn_folder, fp_urdf=fp_urdf, j_type=j_type, N_to_fp_urdf=N_to_fp_urdf, 
                    force_s_max=force_s_max, skip_ph1=True)
    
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
        result = result_queue.get()
        t_solve_list.append(result)

vec = np.array(t_solve_list)
print(f"N: {N}: avg t solve: {np.mean(vec)} \t std t solve {np.std(vec)}")