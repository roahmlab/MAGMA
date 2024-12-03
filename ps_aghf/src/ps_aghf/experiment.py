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
## end of newly imported

from concurrent.futures import TimeoutError
import ipdb
import os
from pebble import ProcessPool
from scikits.odes.odeint import odeint
from scipy.io import savemat
import time
from typing import List

class Experiment:
    def __init__(self, parameter_sets: List[ParameterSetBase], timeout, print_debug,
                 folder_store):
        self.parameter_sets = parameter_sets
        self.timeout = timeout
        self.print_debug = print_debug
        self.folder_store = folder_store
    
    def process_result(self, result, fp_file):
        if len(result.sol) != 0:
            post_aghf = PostAghf(result)
            q_traj_ini, q_traj_fin = post_aghf.get_q_traj_ini_fin(result.sol)
            if hasattr(result, "obs_mat"):
                if len(result.sol > 0):
                    # If cvode 
                    data_matlab = {"q_traj_ini": q_traj_ini, "q_traj_fin": q_traj_fin, 
                                   "obs_mat": result.obs_mat, "fp_urdf": result.fp_urdf}
                    fp_mat = fp_file[:-4] + ".mat"
                    savemat(fp_mat, data_matlab)        
        

    def store_experiment(self, result):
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
                self.process_result(result, fp_file)

    @staticmethod
    def run_single_static(pset, timeout, mode="general", print_debug=False, use_jacobian=True):
        # TODO: This function and `run_single` should be merged.
        aghf = Aghf(pset=pset, mode=mode, print_debug=print_debug, use_jacobian=use_jacobian)

        try:
            t_ini = time.time()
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

    def run_single(self, pset, mode="general", use_jacobian=True):
        aghf = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian)

        try:
            t_ini = time.time()
            if use_jacobian:
                res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
                            y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol,
                                rtol=pset.rel_tol, old_api=False, jacfn=aghf.jac_rhs_pde_scikits)
            else:
                res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
                            y0=pset.init_ps_values.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol,
                                rtol=pset.rel_tol, old_api=False)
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

    def run_parallel(self, max_workers=1, max_tasks=1, use_jacobian=True, debug=False):
        if debug:
            for pset in self.parameter_sets:
                res = self.run_single(pset, use_jacobian=use_jacobian)
                ipdb.set_trace()
        else:
            with ProcessPool(max_workers=max_workers, max_tasks=max_tasks) as pool:
                for pset in self.parameter_sets:
                    future = pool.schedule(self.run_single, args=(pset,), 
                                           kwargs={"use_jacobian": use_jacobian}, 
                                           timeout=self.timeout)
                    callback = self.create_callback_mp(pset)
                    future.add_done_callback(callback)

    def run_seq_and_store(self, use_jacobian=True, debug=False):
        for pset in self.parameter_sets:
            result = self.run_single(pset, use_jacobian=use_jacobian)
            self.store_experiment(result)

    def create_callback_mp(self, pset):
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
    def run_single_static_phase1_phase2(pset, timeout, mode="general", print_debug=False, use_jacobian=True):
        transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf) # only using the encoder and decoder
        X_init = transformer.encode(pset.init_ps_values)

        aghf_wrapper = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type)

        if isinstance(pset, ParameterSetActivatedState):
            # print("Setting activated state constraints")
            aghf_wrapper.set_activated_state_limits(pset.x_lower, pset.x_upper, pset.c_cons, 
                                                         pset.k_cons)
        elif isinstance(pset, ParameterSetActivatedSimpleSphere):
            # print("Setting activated obstacle constraints")
            aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetState):
            aghf_wrapper.set_state_limits(pset.x_lower, pset.x_upper, pset.obs_tau)

        
        flag = aghf_wrapper.constraints_checker(X_init, X_init) # the second X_init is dummy
        
        if not flag: # when the initial guess violate the constraints, do phase1
            aghf = Aghf(pset=pset, mode="phase1", print_debug=print_debug, use_jacobian=use_jacobian)
            try:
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
                sol = res.values.y
                X_post_phase1 = transformer.encode(sol[-1])
                flag_post_phase1 = aghf_wrapper.constraints_checker(X_post_phase1, X_post_phase1) # the second X_init is dummy
                
                """ g_value_for_sphere_obs = aghf_wrapper.get_g_value_for_sphere_obs()

                # breakpoint()
                print("\ncomputed g_value_for_sphere_obs matrix:\n")
                for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
                    print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")"""
                if not flag_post_phase1:
                    print("Phase1 failed!")
                    sol = []
                    t_solve = timeout
                    type_result = ResultType.CVODE_ERROR
                    result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                                pset=pset)
                    return result
                else:
                    print("Phase1 Success!")
            except Exception as err:
                print("exception: ", err)
                sol = []
                t_solve = timeout
                type_result = ResultType.CVODE_ERROR
                result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                            pset=pset)
                return result
        else:
            print("Initial guess is feasible. Phase1 skipped!")
            X_post_phase1 = X_init

       
        
        aghf = Aghf(pset=pset, mode=mode, print_debug=print_debug, use_jacobian=use_jacobian)

        X_post_phase1 = transformer.decode(X_post_phase1).reshape(-1)
        try:
            t_ini = time.time()
            if use_jacobian:
                res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
                            y0=X_post_phase1.reshape(-1), # because of scikits.odes
                                method=pset.method_name, max_steps=pset.max_steps, 
                                atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False, 
                                jacfn=aghf.jac_rhs_pde_scikits)
            else:
                breakpoint()
                res = odeint(rhsfun=aghf.rhs_pde_scikits, tout=pset.s_span, 
                            y0=X_post_phase1.reshape(-1), # because of scikits.odes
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

        breakpoint()
        result = ResultBase(sol=sol, t_solve=t_solve, timeout=timeout, type_result=type_result, 
                            pset=pset)
        return result