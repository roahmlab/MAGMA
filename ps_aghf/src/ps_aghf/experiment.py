from .aghf import Aghf
from .aghf import PostAghf
from .constants import ResultType
from .error import CustomError
from .parameter_set import ParameterSetBase
from .result import ResultBase
from .utils import save_to_pickle

## newly imported:
from .cheb import Cheb
import aghf_pybind
from .parameter_set import ParameterSetBase
from .parameter_set import ParameterSetActivatedState
from .parameter_set import ParameterSetActivatedSimpleSphere
from .parameter_set import ParameterSetState
from .parameter_set import ParameterSetActivated
## end of newly imported

from concurrent.futures import TimeoutError
import ipdb
from ipdb import set_trace
import os
import copy
import numpy as np
from pebble import ProcessPool
from scikits.odes.odeint import odeint
from scipy.io import savemat
import time
from typing import List

class Experiment:
    def __init__(self, parameter_sets: List[ParameterSetBase], timeout, print_debug, folder_store):
        """
        Initializes the Experiment class.

        Args:
            - parameter_sets (List[ParameterSetBase]): A list of parameter sets.
            - timeout (int): The timeout value for the experiment.
            - print_debug (bool): Flag to enable or disable debug printing.
            - folder_store (str): The folder path to store experiment results.
        """
        self.parameter_sets = parameter_sets
        self.timeout = timeout
        self.print_debug = print_debug
        self.folder_store = folder_store
    
    def process_result(self, result, fp_file):
        """
        Processes the result of an experiment and saves relevant data to a .mat file.

        Args:
            - result (object): The result object containing the solution and other relevant data.
            - fp_file (str): The file path where the .mat file will be saved.

        Returns:
            - None
        """
        if len(result.sol) != 0:
            
            post_aghf = PostAghf(result)
            q_traj_ini, q_traj_fin = post_aghf.get_q_traj_ini_fin(result.sol)
            # ipdb.set_trace()
            if hasattr(result, "obs_mat") and (result.obs_mat is not None):
                if len(result.sol > 0):
                    # If cvode 
                    data_matlab = {"q_traj_ini": q_traj_ini, "q_traj_fin": q_traj_fin, 
                                   "obs_mat": result.obs_mat, "fp_urdf": result.fp_urdf}
                    fp_mat = fp_file[:-4] + ".mat"
                    savemat(fp_mat, data_matlab)
        

    def store_experiment(self, result):
        """
        Stores the experiment result to a pickle file and processes the result.

        Args:
            - result (dict or list of dict): The result of the experiment. It can be a single dictionary 
                           or a list of dictionaries if multiple trials were run per parameter set.

        Returns:
            - None
        """
        # result might be a dictionary or a list of dictionaries
        #   it is a list of dictionaries when we are running multiple trials per parameter set
        #   else it is just a dictionary

        if self.folder_store is None:
            return
        else:
            
            if isinstance(result, list):
                unique_name = result[0].generate_uniquename() + ".pkl"
            else:
                unique_name = result.generate_uniquename() + ".pkl"

            fp_file = os.path.join(self.folder_store, unique_name)
            save_to_pickle(result, fp_file)
            
            # Store a mat file that stores q_traj, obs_mat, fp_urdf
            # This logic could be incorporated into post_processing.py
            if isinstance(result, list):
                self.process_result(result[0], fp_file)
            else:
                # ipdb.set_trace()
                self.process_result(result, fp_file)

    @staticmethod
    def run_single_static(pset, timeout, mode="general", print_debug=False, use_jacobian=True, scaling=1.0):
        """
        Solves the AGHF.

        Args:
            - pset (object): Parameter set containing initial values, method name, tolerances, and other configurations.
            - timeout (float): Maximum allowed time for the solver to run.
            - mode (str, optional): Mode of operation for the AGHF solver. Default is "general".
            - print_debug (bool, optional): Flag to enable or disable debug printing. Default is False.
            - use_jacobian (bool, optional): Flag to indicate whether to use the Jacobian matrix in the solver. Default is True.

        Returns:
            - result (ResultBase): An object containing the solution, time taken to solve, timeout value, result type, and parameter set.
        """
        # TODO: This function and `run_single` should be merged.
        aghf = Aghf(pset=pset, mode=mode, print_debug=print_debug, use_jacobian=use_jacobian, scaling=scaling)

        try:
            t_ini = time.time()
            # import pdb; pdb.set_trace()
            if use_jacobian:
                res = odeint(rhsfun=aghf.rhs_pde_scikits_timescaling, tout=pset.s_span, 
                            y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False, 
                                jacfn=aghf.jac_rhs_pde_scikits_timescaling)
            else:
                res = odeint(rhsfun=aghf.rhs_pde_scikits_timescaling, tout=pset.s_span, 
                            y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False)                
            t_solve = time.time() - t_ini
            sol = res.values.y
            type_result = ResultType.SUCCESS
        except Exception as err:
            print("exception: ", err)
            sol = []
            t_solve = timeout
            type_result = ResultType.CVODE_ERROR
        
        result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                            pset=pset)
        return result        

    @staticmethod
    def run_single_static_no_timescaling(pset, timeout, mode="general", print_debug=False, use_jacobian=True):
        # TODO: This function and `run_single` should be merged.
        aghf = Aghf(pset=pset, mode=mode, print_debug=print_debug, use_jacobian=use_jacobian)

        try:
            t_ini = time.time()
            # import pdb; pdb.set_trace()
            if use_jacobian:
                res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
                            y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False, 
                                jacfn=aghf.jac_rhs_pde_scikits)
            else:
                res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
                            y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False)                
            t_solve = time.time() - t_ini
            sol = res.values.y
            type_result = ResultType.SUCCESS
        except Exception as err:
            print("exception: ", err)
            sol = []
            t_solve = timeout
            type_result = ResultType.CVODE_ERROR

        result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                            pset=pset)
        return result

    def run_single(self, pset, mode="general", use_jacobian=True, skip_ph1=False):
        """
        Solves the AGHF.

        Args:
            - pset (object): Parameter set containing initial values, method name, tolerances, and other configurations.
            - mode (str, optional): Mode of operation for the AGHF solver. Default is "general".
            - use_jacobian (bool, optional): Flag to indicate whether to use the Jacobian matrix in the solver. Default is True.

        Returns:
            - result (ResultBase): An object containing the solution, time taken to solve, timeout value, result type, and parameter set.
        """
        DUMMY_TIMEOUT_PH1 = 0.0
        
        # Obtaining initial guess for Phase 1 / Phase 2
        transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf) # only using the encoder and decoder
        X_init = transformer.encode(pset.init_ps_values)
        Xd_init = np.dot(pset.D, X_init).astype(dtype=np.double, order='F')
        # Checking initial guess
        aghf_pre = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian, 
                        scaling=getattr(pset, "time_scaling_factor", 1.0) )
        
        t_ini = time.time()
        if skip_ph1:
            flag = True
            X_post_phase1 = X_init
        else:
            flag = aghf_pre.aghf_wrapper.constraints_checker(X_init, Xd_init)
        
        # Do phase 1 if required
        if not flag:
            aghf_ph1 = Aghf(pset=pset, mode="phase1", use_jacobian=use_jacobian, 
                            scaling=getattr(pset, "time_scaling_factor", 1.0))
            try:
                if use_jacobian:
                    res = odeint(rhsfun=aghf_ph1.rhs_pde_scikits_timescaling, tout=pset.s_span, 
                                y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                    method=pset.method_name, max_steps=pset.max_steps, 
                                    atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False, 
                                    jacfn=aghf_ph1.jac_rhs_pde_scikits_timescaling)
                else:
                    res = odeint(rhsfun=aghf_ph1.rhs_pde_scikits_timescaling, tout=pset.s_span, 
                                y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                    method=pset.method_name, max_steps=pset.max_steps, 
                                    atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False)                
                sol = res.values.y
                X_post_phase1 = transformer.encode(sol[-1])
                Xd_post_phase1 = dXi = np.dot(pset.D, X_post_phase1).astype(dtype=np.double, order='F')
                flag_post_phase1 = aghf_ph1.aghf_wrapper.constraints_checker(X_post_phase1, Xd_post_phase1)
                # g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()
                # for i, node in enumerate(g_value_for_upper_and_lower):
                #     print(f"\nfor {i}th node:")
                #     print(node)
                # if (flag):
                #     print("All clear, no node is vilolating the state limits.\n")
                # else:
                #     print("State limits violated.\n")
                
                """ g_value_for_sphere_obs = aghf_wrapper.get_g_value_for_sphere_obs()

                # breakpoint()
                print("\ncomputed g_value_for_sphere_obs matrix:\n")
                for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
                    print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")"""
                if not flag_post_phase1:
                    print("Phase1 failed!")
                    sol = []
                    t_solve = DUMMY_TIMEOUT_PH1
                    type_result = ResultType.CVODE_ERROR
                    result = ResultBase(sol=sol, t_solve=t_solve, timeout=DUMMY_TIMEOUT_PH1, type_result=type_result, 
                                pset=pset)
                    return result
                else:
                    print("Phase1 Success!")
            except Exception as err:
                print("exception: ", err)
                sol = []
                t_solve = DUMMY_TIMEOUT_PH1
                type_result = ResultType.CVODE_ERROR
                result = ResultBase(sol=sol, t_solve=t_solve, timeout=DUMMY_TIMEOUT_PH1, type_result=type_result, 
                            pset=pset)
                return result
        else:
            print("Initial guess is feasible. Phase1 skipped!")
            X_post_phase1 = X_init
                    
        aghf_ph2 = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian, scaling=getattr(pset, "time_scaling_factor", 1.0))
        X_post_phase1 = transformer.decode(X_post_phase1).reshape(-1)
        try:
            if use_jacobian:
                res = odeint(rhsfun=aghf_ph2.rhs_pde_scikits_timescaling, tout=pset.s_span,
                             y0=X_post_phase1,
                             method=pset.method_name, max_steps=pset.max_steps,
                             atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False,
                             jacfn=aghf_ph2.jac_rhs_pde_scikits_timescaling)
            else:
                res = odeint(rhsfun=aghf_ph2.rhs_pde_scikits_timescaling, tout=pset.s_span,
                             y0=X_post_phase1,
                             method=pset.method_name, max_steps=pset.max_steps,
                             atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False)
            t_solve = time.time() - t_ini
            sol = res.values.y
            type_result = ResultType.SUCCESS
        except Exception as err:
            print("exception: ", err)
            sol = []
            t_solve = self.timeout
            type_result = ResultType.CVODE_ERROR
        
        result = ResultBase(sol=sol, t_solve=t_solve, timeout=self.timeout, 
                            type_result=type_result, pset=pset)
        return result            
        
        #######################

        # try:
        #     t_ini = time.time()
        #     if use_jacobian:
        #         # res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
        #         #             y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
        #         #                 method=pset.method_name, max_steps=pset.max_steps, 
        #         #                 atol=pset.abs_tol,
        #         #                 rtol=pset.rel_tol, old_api=False, jacfn=aghf.jac_rhs_pde_scikits)
        #         res = odeint(rhsfun=aghf_rhs, tout=pset.s_span, 
        #                     y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
        #                         method=pset.method_name, max_steps=pset.max_steps, 
        #                         atol=pset.abs_tol,
        #                         rtol=pset.rel_tol, old_api=False, jacfn=aghf.jac_rhs_pde_scikits)
        #     else:
        #         # res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
        #         #             y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
        #         #                 method=pset.method_name, max_steps=pset.max_steps, 
        #         #                 atol=pset.abs_tol,
        #         #                 rtol=pset.rel_tol, old_api=False)
        #         res = odeint(rhsfun=aghf_rhs, tout=pset.s_span, 
        #                     y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
        #                         method=pset.method_name, max_steps=pset.max_steps, 
        #                         atol=pset.abs_tol,
        #                         rtol=pset.rel_tol, old_api=False)
        #     t_solve = time.time() - t_ini
        #     sol = res.values.y
        #     type_result = ResultType.SUCCESS  
        # except Exception as err:
        #     print("exception: ", err)
        #     sol = []
        #     t_solve = self.timeout
        #     type_result = ResultType.CVODE_ERROR
        
        # result = ResultBase(sol=sol, t_solve=t_solve, timeout=self.timeout, 
        #                     type_result=type_result, pset=pset)
        # return result

    def run_parallel(self, max_workers=1, max_tasks=1, use_jacobian=True, debug=False, skip_ph1=False):
        """
        Solves multiple AGHFs in parallel.

        Args:
            - max_workers (int, optional): The maximum number of worker processes to use. Defaults to 1.
            - max_tasks (int, optional): The maximum number of tasks per worker. Defaults to 1.
            - use_jacobian (bool, optional): Whether to use the Jacobian in the computations. Defaults to True.
            - debug (bool, optional): If True, runs in single-threaded mode for debugging purposes. Defaults to False.
        """
        if debug:
            for pset in self.parameter_sets:
                res = self.run_single(pset, use_jacobian=use_jacobian, skip_ph1=skip_ph1)
                # ipdb.set_trace()
                self.store_experiment(res)
        else:
            with ProcessPool(max_workers=max_workers, max_tasks=max_tasks) as pool:
                for pset in self.parameter_sets:
                    future = pool.schedule(self.run_single, args=(pset,), 
                                           kwargs={"use_jacobian": use_jacobian, "skip_ph1": skip_ph1}, 
                                           timeout=self.timeout)
                    callback = self.create_callback_mp(pset)
                    future.add_done_callback(callback)

    def run_seq_and_store(self, use_jacobian=True, debug=False):
        """
        Runs a sequence of experiments using the provided parameter sets and stores the results.

        Args:
            - use_jacobian (bool, optional): Flag to indicate whether to use the Jacobian in the experiment. Defaults to True.
            - debug (bool, optional): Flag to indicate whether to run in debug mode. Defaults to False.
        """
        for pset in self.parameter_sets:
            result = self.run_single(pset, use_jacobian=use_jacobian)
            self.store_experiment(result)

    def create_callback_mp(self, pset):
        """
        Creates a callback function to handle the completion of a multiprocessing task.
        Args:
            - pset: A parameter set object containing various parameters for the task.
        Returns:
            - A callback function that processes the result of the task when it is done.
              The callback function handles different types of exceptions, including
              TimeoutError and general exceptions, and stores the result of the task
              using the `store_experiment` method.
        """
        def task_done(future):
            try:
                result = future.result()
            except TimeoutError as error:
                print("Timeout was triggered.")
                result = ResultBase(sol=[], t_solve=self.timeout, timeout=self.timeout, 
                                    type_result=ResultType.TIMEOUT, pset=pset)
            except Exception as error:
                print("Uncaught exception when trying to access `future.result()` raised %s" % error)
                print(error)  # traceback of the function
                print("k:", pset.k)
                print("p: ", pset.p)
                print("N: ", pset.N)
                print("s_max: ", pset.s_max)
                if hasattr(pset, 'c_cons'):
                    print("c_cons: ", pset.c_cons)
                    print("k_cons: ", pset.k_cons)
                result = ResultBase(sol=[], t_solve=self.timeout, timeout=self.timeout,
                                    type_result=ResultType.OTHER_ERROR, pset=pset)
            
            self.store_experiment(result)

        return task_done
    
    @staticmethod
    def run_single_static_phase1_phase2(pset, timeout, mode="general", print_debug=False, use_jacobian=True, scaling=1.0, pset_ph1=None,
                                        force_ph2=False):
        
        """
        Args:
            ...
            force_ph2: will force running phase 2 even if phase 1 failed
        
        """
        if pset_ph1 is None:
            pset_ph1 = copy.deepcopy(pset)
        
        # set_trace()
        # Verify that pset_ph1 and pset are consistent
        if (pset_ph1.p != pset.p) or (pset_ph1.N != pset.N) or (not np.array_equal(pset_ph1.X0, pset.X0)) or (not np.array_equal(pset_ph1.Xf, pset.Xf)):
            raise ValueError("pset_ph1 and pset are not consistent(difference in p or N or X0 or Xf)")        

        print("Executing run_single_static_phase1_phase2.")
        transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf) # only using the encoder and decoder
        X_init = transformer.encode(pset.init_ps_values)
        Xd_init = np.dot(pset.D, X_init).astype(dtype=np.double, order='F')
        
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, scaling_val=scaling, use_jacobian=use_jacobian)

        if isinstance(pset, ParameterSetActivatedState):
            # print("Setting activated state constraints")
            aghf_wrapper.set_activated_state_limits(pset.x_lower, pset.x_upper, pset.c_cons, 
                                                         pset.k_cons)
        elif isinstance(pset, ParameterSetActivatedSimpleSphere):
            # print("Setting activated obstacle constraints")
            aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetState):
            aghf_wrapper.set_state_limits(pset.x_lower, pset.x_upper, pset.obs_tau)
        elif isinstance(pset, ParameterSetActivated):
            if pset.cons_flag[0]:
                print("Setting activated obstacle constraints")
                if (pset.obs_mat is None):
                    raise Exception("Obstacle mat not set for obstacle constraints.")
                aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons_obs, pset.k_cons_obs)
            if pset.cons_flag[1]:
                print("Setting activated state constraints")
                if (pset.x_lower_state is None or pset.x_upper_state is None):
                    raise Exception("State limits not set for state constraints.")
                aghf_wrapper.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
            if pset.cons_flag[2]:
                print("Setting activated input constraints")
                if (pset.u_lower_input is None or pset.u_upper_input is None):
                    raise Exception("Input limits not set for input constraints.")
                aghf_wrapper.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)
            if pset.cons_flag[3]:
                print("Setting activated input constraints at endpoint")
                if (pset.u_lower_input_endpoint is None or pset.u_upper_input_endpoint is None):
                    raise Exception("Input endpoint limits not set for input endpoint constraints.")
                aghf_wrapper.set_activated_input_limits_endpoint(pset.u_lower_input_endpoint, pset.u_upper_input_endpoint, pset.c_cons_input_endpoint, pset.k_cons_input_endpoint)
            if pset.cons_flag[4]:
                print("TBD: Implement contact constraints")
            if pset.cons_flag[5]:
                print("TBD: Implement tracking constraints")


        print("Checking initial trajectory.")
        flag = aghf_wrapper.constraints_checker(X_init, Xd_init)
        # g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()
        # for i, node in enumerate(g_value_for_upper_and_lower):
        #     print(f"\nfor {i}th node:")
        #     print(node)
        # if (flag):
        #     print("All clear, no node is vilolating the state limits.\n")
        # else:
        #     print("State limits violated.\n")
        
        if not flag: # when the initial guess violate the constraints, do phase1
            print("Initial trajectory violate constraints, proceed to phase1.")
            aghf_ph1 = Aghf(pset=pset_ph1, mode="phase1", print_debug=print_debug, use_jacobian=use_jacobian, scaling=scaling)
            try:
                t_ini = time.time()
                if use_jacobian:
                    res = odeint(rhsfun=aghf_ph1.rhs_pde_scikits_timescaling, tout=pset_ph1.s_span, 
                                y0=pset_ph1.init_ps_values.reshape(-1), # because of scikits.odes
                                    method=pset_ph1.method_name, max_steps=pset_ph1.max_steps, 
                                    atol=pset_ph1.abs_tol, rtol=pset_ph1.rel_tol, old_api=False, 
                                    jacfn=aghf_ph1.jac_rhs_pde_scikits_timescaling)
                else:
                    res = odeint(rhsfun=aghf_ph1.rhs_pde_scikits_timescaling, tout=pset_ph1.s_span, 
                                y0=pset_ph1.init_ps_values.reshape(-1), # because of scikits.odes
                                    method=pset_ph1.method_name, max_steps=pset_ph1.max_steps, 
                                    atol=pset_ph1.abs_tol, rtol=pset_ph1.rel_tol, old_api=False)  
                t_solve = time.time() - t_ini
                print(f"solve time for phase1: {t_solve}")
                sol = res.values.y
                X_post_phase1 = transformer.encode(sol[-1])
                Xd_post_phase1 = dXi = np.dot(pset.D, X_post_phase1).astype(dtype=np.double, order='F')
                flag_post_phase1 = aghf_wrapper.constraints_checker(X_post_phase1, Xd_post_phase1)
                # g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()
                # for i, node in enumerate(g_value_for_upper_and_lower):
                #     print(f"\nfor {i}th node:")
                #     print(node)
                # if (flag):
                #     print("All clear, no node is vilolating the state limits.\n")
                # else:
                #     print("State limits violated.\n")
                
                """ g_value_for_sphere_obs = aghf_wrapper.get_g_value_for_sphere_obs()

                # breakpoint()
                print("\ncomputed g_value_for_sphere_obs matrix:\n")
                for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
                    print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")"""
                if flag_post_phase1:
                    print("Phase1 Success!")
                elif force_ph2:
                    print("Phase1 Failed but we are forcing Phase2!")
                else:
                    print("Phase1 failed!")
                    sol = []
                    t_solve = timeout
                    type_result = ResultType.CVODE_ERROR
                    result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                                pset=pset, pset_ph1=pset_ph1)
                    return result                    
                    
                # if not flag_post_phase1:
                #     print("Phase1 failed!")
                #     sol = []
                #     t_solve = timeout
                #     type_result = ResultType.CVODE_ERROR
                #     result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                #                 pset=pset, pset_ph1=pset_ph1)
                #     return result
                # else:
                #     print("Phase1 Success!")
            except Exception as err:
                print("exception: ", err)
                sol = []
                t_solve = timeout
                type_result = ResultType.CVODE_ERROR
                result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                            pset=pset, pset_ph1=pset_ph1)
                return result
        else:
            print("Initial guess is feasible. Phase1 skipped!")
            X_post_phase1 = X_init
        
        print("Proceed to Phase2.")
        aghf = Aghf(pset=pset, mode=mode, print_debug=print_debug, use_jacobian=use_jacobian, scaling=scaling)
        X_post_phase1 = transformer.decode(X_post_phase1).reshape(-1)
        try:
            t_ini = time.time()
            if use_jacobian:
                res = odeint(rhsfun=aghf.rhs_pde_scikits_timescaling, tout=pset.s_span, 
                            y0=X_post_phase1, # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False, 
                                jacfn=aghf.jac_rhs_pde_scikits_timescaling)
            else:
                res = odeint(rhsfun=aghf.rhs_pde_scikits_timescaling, tout=pset.s_span, 
                            y0=X_post_phase1, # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False)             
            t_solve = time.time() - t_ini
            print(f"solve time for phase2: {t_solve}")     
            sol = res.values.y
            type_result = ResultType.SUCCESS
        except Exception as err:
            print("exception: ", err)
            sol = []
            t_solve = timeout
            type_result = ResultType.CVODE_ERROR

        #breakpoint()
        result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                            pset=pset, pset_ph1=pset_ph1)
        return result