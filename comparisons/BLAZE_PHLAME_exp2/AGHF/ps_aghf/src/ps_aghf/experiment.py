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
    def __init__(self, parameter_sets_ph2, timeout, print_debug, folder_store, parameter_sets_ph1=None, stop_criteria=None):
        """
        Initializes the Experiment class.

        Args:
            - parameter_sets (List[ParameterSetBase]): A list of parameter sets.
            - timeout (int): The timeout value for the experiment.
            - print_debug (bool): Flag to enable or disable debug printing.
            - folder_store (str): The folder path to store experiment results.
        """
        self.parameter_sets_ph1 = parameter_sets_ph1
        self.parameter_sets_ph2 = parameter_sets_ph2
        self.timeout = timeout
        self.print_debug = print_debug
        self.folder_store = folder_store
        self.curr_aghf = None
        self.use_roots = False if stop_criteria is None else True
        self.stop_criteria_value = stop_criteria['value'] if stop_criteria is not None else None
        self.stop_criteria_type = stop_criteria['type'] if stop_criteria is not None else None
        self.roots = {'rootfn' : self.rootfn, 'nr_rootfns' : 1} if self.use_roots else {}

        self.is_phase1 = True
        self.curr_pset = None
        self.ph2_truncate_s = None
        self.ph2_truncate_AF = None
        self.captured = False
        self.curr_min_AF = np.inf
        self.curr_min_s = 0
        self.curr_min_ps_values = None
        self.curr_truncate_ps_values = None
    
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
            # breakpoint()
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
        # breakpoint()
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
    
    def rootfn(self, s, ps_values, g, user_data=None):
        # breakpoint()
        assert(self.curr_aghf is not None)
        # assert(self.curr_aghf.curr_d_ps_value_ds is not None)
        # assert(self.curr_aghf.curr_s is not None)
        # assert(self.curr_aghf.curr_ps_values is not None)
        # here we can avoid recompute rhs by storing the rhs value in a member variable


        # if self.is_phase1:
        #     curr_d_ps_value_ds = self.curr_aghf.rhs_pde_timescaling(s, ps_values)
        #     curr_norm = np.linalg.norm(curr_d_ps_value_ds, ord=np.inf)
        #     # breakpoint()
        #     g[0] = curr_norm - self.stop_criteria_value
        # else:
        _, _, curr_AF = self.get_action_functional_with_barrier(ps_values, 1e-2, self.curr_pset, self.is_phase1)

        
        # print(f"curr_AF={curr_AF} at s={s}, percentage_dec = {abs(self.curr_min_AF - curr_AF) / curr_AF}")
        # if AF encounter a flat
        if s - self.curr_min_s > 20 and abs(self.curr_min_AF - curr_AF) / curr_AF < 0.025:
            self.curr_truncate_s = s
            self.curr_truncate_AF = curr_AF
            self.curr_truncate_ps_values = ps_values
            # breakpoint()
            g[0] = -1
        # else it is not a flat
        elif curr_AF < self.curr_min_AF:
            self.curr_min_s = s
            self.curr_min_AF = curr_AF
            self.curr_min_ps_values = ps_values
            g[0] = 1
        # if AF increase by 20 percent from the most recent minumum
        elif (curr_AF - self.curr_min_AF) / self.curr_min_AF > 0.20:
            self.curr_truncate_s = s
            self.curr_truncate_AF = curr_AF
            self.curr_truncate_ps_values = ps_values
            # breakpoint()
            g[0] = -1
        else:
            g[0] = 1
        
        if s > 490:
            self.curr_truncate_s = s
            self.curr_truncate_AF = curr_AF
            self.curr_truncate_ps_values = ps_values
            g[0] = -1

        ###########################################################################################

        # if self.is_phase1:
        #     curr_d_ps_value_ds = self.curr_aghf.rhs_pde_timescaling(s, ps_values)
        #     curr_norm = np.linalg.norm(curr_d_ps_value_ds, ord=np.inf)
        #     # breakpoint()
        #     g[0] = curr_norm - self.stop_criteria_value
        # else:
        # #     ######################### new stop criteria test code ###########################
        #     _, _, curr_AF = self.get_action_functional_with_barrier(ps_values, 1e-2, self.curr_pset, self.is_phase1)

            
        #     # print(f"curr_AF={curr_AF} at s={s}, percentage_dec = {abs(self.curr_min_AF - curr_AF) / curr_AF}")
        #     # if AF encounter a flat
        #     if s - self.curr_min_s > 2.5 and abs(self.curr_min_AF - curr_AF) / curr_AF < 0.025 and not self.captured:
        #         self.ph2_truncate_s = s
        #         self.ph2_truncate_AF = curr_AF
        #         g[0] = 1
        #         self.captured = True
        #     # else it is not a flat
        #     elif curr_AF < self.curr_min_AF and not self.captured:
        #         self.curr_min_s = s
        #         self.curr_min_AF = curr_AF
        #         g[0] = 1
        #     # if AF increase by 20 percent from the most recent minumum
        #     elif (curr_AF - self.curr_min_AF) / self.curr_min_AF > 0.20 and not self.captured:
        #         self.ph2_truncate_s = s
        #         self.ph2_truncate_AF = curr_AF
        #         g[0] = 1
        #         self.captured = True
        #     else:
        #         g[0] = 1
            
        #     if s > 100:
        #         g[0] = -1

            ########################## dx_dx < 2.5 test code ###############################
        # curr_d_ps_value_ds = self.curr_aghf.rhs_pde_timescaling(s, ps_values)
        # curr_norm = np.linalg.norm(curr_d_ps_value_ds, ord=np.inf)
        # if curr_norm < self.stop_criteria_value and not self.captured:
        #     _, _, curr_AF = self.get_action_functional_with_barrier(ps_values, 1e-2, self.curr_pset, self.is_phase1)
        #     self.ph2_truncate_s = s
        #     self.ph2_truncate_AF = curr_AF
        #     self.captured = True
        # g[0] = 1
        # if s > 100:
        #     g[0] = -1
            ########################## dx_dx < 2.5 test code ###############################
        ###########################################################################################
        # breakpoint()

        # breakpoint()

        # _, _, curr_AF = self.get_action_functional_with_barrier(ps_values, 1e-2, self.curr_pset, self.is_phase1)
        # print(f"curr_AF = {curr_AF} at s = {s}, prev_AF = {self.prev_AF}")

        # if curr_AF > self.prev_AF:
        #     print(f"curr_AF = {curr_AF} > prev_AF = {self.prev_AF}")

        # self.prev_AF = curr_AF

        



        # breakpoint()
        # Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.curr_aghf.get_Xi_dXi_ddXi_evol(ps_values)
        # dX_ds = self.curr_aghf.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf)

        # breakpoint()


        

        # curr_dA_ds = self.curr_aghf.compute_dA_ds(s, ps_values)

        # print(f"curr_dA_ds: {curr_dA_ds} at s = {s}")


        # breakpoint()

        # breakpoint()
        # curr_d_ps_value_ds = self.curr_aghf.rhs_pde_timescaling(s, ps_values)
        # curr_d_ps_value_ds_beta = self.curr_aghf.rhs_pde_timescaling(self.curr_aghf.curr_s[-1], self.curr_aghf.curr_ps_values[-1])
        # breakpoint()
        # assert(abs(curr_d_ps_value_ds - self.curr_aghf.curr_d_ps_value_ds) < 0.001)
        # breakpoint()
        # curr_d_ps_value_ds = self.curr_aghf.rhs_pde_timescaling(s, ps_values)

        # breakpoint()

        # curr_d_ps_value_ds = self.curr_aghf.rhs_pde_timescaling(s, ps_values)
        # curr_d_ps_value_ds_beta = self.curr_aghf.rhs_pde_timescaling(self.curr_aghf.curr_s[-1], self.curr_aghf.curr_ps_values[-1])
        # breakpoint()
        # assert(abs(curr_d_ps_value_ds - self.curr_aghf.curr_d_ps_value_ds) < 0.001)
        # curr_norm = np.linalg.norm(curr_d_ps_value_ds, ord=np.inf)
        # breakpoint()
        # g[0] = curr_norm - self.stop_criteria_value
        # curr_norm = np.linalg.norm(curr_d_ps_value_ds, np.inf)
        # print(f"curr_inf_norm = {curr_norm}, at s = {s}")

        # if s == 0.001:
        #     print("in rootfn, ps_values:")
        #     print(ps_values)


        # print(f"at s = {s}, curr_norm = {curr_norm}")

        # print(f"curr_norm: {curr_norm} at s = {s}")

        # breakpoint()
        # g[0] = curr_norm - self.stop_criteria_value
        # g[0] = 1
        # g[0] = curr_dA_ds
        # breakpoint()
    
    def get_action_functional_with_barrier(self, ps_values, dt, pset, is_phase1):
        """
        Calculate the action functional with barriers for given Xi and dXi.

        This method computes the action functional in 3 ways:
        1. Only the action functional (excluding barriers)
        2. Only the barriers
        3. The entire action functional (including barriers)

        Parameters:
            - Xi (np.ndarray): The state variable for which the action functional is to be computed.
            - dXi (np.ndarray): The derivative of the state variable Xi.
            - dt (float): time step to use for the riemman sum

        Returns
            - computed action functional excluding barriers (float)
            - computed barriers (float)
            - computed action functional with barriers (float)
        """
        num_steps = int((2 / dt) + 1)
        t = np.linspace(pset.cheb_t[0], pset.cheb_t[-1], num_steps)
        # breakpoint()
        X_spec_t, Xd_spec_t = pset.get_X_Xd_spec_t(ps_values, t)

        total_L, total_b, total_L_b = 0, 0, 0

        for i in range(len(t)):
            L, b, L_b = 0, 0, 0

            if is_phase1:
                if (t[i] == pset.cheb_t[0] or t[i] == pset.cheb_t[-1]):
                    L, b, L_b = self.curr_aghf.aghf_wrapper.update_L_with_barrier_phase1(X_spec_t[i], Xd_spec_t[i], True)
                else:
                    L, b, L_b = self.curr_aghf.aghf_wrapper.update_L_with_barrier_phase1(X_spec_t[i], Xd_spec_t[i], False)
            else:
                if (t[i] == pset.cheb_t[0] or t[i] == pset.cheb_t[-1]):
                    L, b, L_b = self.curr_aghf.aghf_wrapper.update_L_with_barrier(X_spec_t[i], Xd_spec_t[i], True)
                else:
                    L, b, L_b = self.curr_aghf.aghf_wrapper.update_L_with_barrier(X_spec_t[i], Xd_spec_t[i], False)

            total_L += L * dt
            total_b += b * dt
            total_L_b += L_b * dt

        return total_L, total_b, total_L_b
    
    def exp_compute_along_s(self, dt, sol, s_span, pset, is_phase1=False):
        num_trajectories = sol.shape[0]
        # real_s_span = s_span[ : num_trajectories]
        action_functional_with_barrier_vec = np.zeros(num_trajectories)
        for ii in range(num_trajectories):
            ps_values = sol[ii, :]
            # breakpoint()
            _, _, action_functional_with_barrier_vec[ii] = self.get_action_functional_with_barrier(ps_values, dt, pset, is_phase1)
        return action_functional_with_barrier_vec


    def run_single(self, pset, pset_ph1=None, mode="general", use_jacobian=True, skip_ph1=False, force_ph2=False):
        """
        Solves the AGHF.

        Args:
            - pset (object): Parameter set containing initial values, method name, tolerances, and other configurations.
            - mode (str, optional): Mode of operation for the AGHF solver. Default is "general".
            - use_jacobian (bool, optional): Flag to indicate whether to use the Jacobian matrix in the solver. Default is True.

        Returns:
            - result (ResultBase): An object containing the solution, time taken to solve, timeout value, result type, and parameter set.
        """

        
        # ipdb.set_trace()

        if pset_ph1 is None:
            pset_ph1 = copy.deepcopy(pset)

        DUMMY_TIMEOUT_PH1 = 0.0

        if (pset_ph1.p != pset.p) or (pset_ph1.N != pset.N) or (not np.array_equal(pset_ph1.X0, pset.X0)) or (not np.array_equal(pset_ph1.Xf, pset.Xf)):
            raise ValueError("pset_ph1 and pset are not consistent(difference in p or N or X0 or Xf)")
        
        # Obtaining initial guess for Phase 1 / Phase 2
        transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf) # only using the encoder and decoder
        X_init = transformer.encode(pset.init_ps_values)
        Xd_init = np.dot(pset.D, X_init).astype(dtype=np.double, order='F')
        # Checking initial guess
        aghf_pre = Aghf(pset=pset_ph1, mode=mode, use_jacobian=use_jacobian, 
                        scaling=getattr(pset_ph1, "time_scaling_factor", 1.0) )
        


        if skip_ph1:
            flag = True
            X_post_phase1 = X_init
        else:
            flag = aghf_pre.aghf_wrapper.constraints_checker(X_init, Xd_init)

        # flag = False
        # Do phase 1 if required
        s_truncate_ph1 = -2
        post_ph1_stats = {}

        # ipdb.set_trace()

        if not flag:
            
            aghf_ph1 = Aghf(pset=pset_ph1, mode="phase1", use_jacobian=use_jacobian, 
                            scaling=getattr(pset_ph1, "time_scaling_factor", 1.0))
            self.curr_aghf = aghf_ph1

            # breakpoint()
            self.prev_AF = np.inf
            self.is_phase1 = True
            self.curr_pset = pset_ph1
            self.curr_truncate_s = 0
            self.curr_truncate_ps_values = None
            self.curr_truncate_AF = np.inf
            self.curr_min_s = 0
            self.curr_min_ps_values = None
            self.curr_min_AF = np.inf
            try:
                t_ini_ph1 = time.time()
                if use_jacobian:
                    res = odeint(rhsfun=aghf_ph1.rhs_pde_scikits_timescaling, tout=pset_ph1.s_span, 
                                y0=pset_ph1.init_ps_values.reshape(-1), # because of scikits.odes
                                    method=pset_ph1.method_name, max_steps=pset_ph1.max_steps, 
                                    atol=pset_ph1.abs_tol, rtol=pset_ph1.rel_tol, old_api=False, 
                                    jacfn=aghf_ph1.jac_rhs_pde_scikits_timescaling, **self.roots)
                else:
                    res = odeint(rhsfun=aghf_ph1.rhs_pde_scikits_timescaling, tout=pset_ph1.s_span, 
                                y0=pset_ph1.init_ps_values.reshape(-1), # because of scikits.odes
                                    method=pset_ph1.method_name, max_steps=pset_ph1.max_steps, 
                                    atol=pset_ph1.abs_tol, rtol=pset_ph1.rel_tol, old_api=False, **self.roots)  

                s_truncate_ph1 = pset_ph1.s_span[-1]
                if res.roots.t is not None:
                    print(f"phase1 solver truncate at s = {res.roots.t[0]}")
                    s_truncate_ph1 = res.roots.t[0]
                t_solve_ph1 = time.time() - t_ini_ph1              
                sol = res.values.y
                sol_ph1 = sol

                post_ph1_stats["ph1_truncate_s"] = self.curr_truncate_s
                post_ph1_stats["ph1_truncate_ps_values"] = self.curr_truncate_ps_values
                post_ph1_stats["ph1_truncate_AF"] = self.curr_truncate_AF
                post_ph1_stats["ph1_min_s"] = self.curr_min_s
                post_ph1_stats["ph1_min_ps_values"] = self.curr_min_ps_values
                post_ph1_stats["ph1_min_AF"] = self.curr_min_AF

                # ph1_truncate_s = self.curr_truncate_s
                # ph1_truncate_ps_valuse = self.curr_truncate_ps_values
                # ph1_truncate_AF = self.curr_truncate_AF

                # ph1_min_ps_values = self.curr_

                # bug: compute along s only support phase2!
                # action_functional_with_barrier_vec = self.exp_compute_along_s(dt=1e-2, sol=sol, s_span=pset_ph1.s_span, pset=pset_ph1, is_phase1=True)
                # best_idx_ph1 = np.argmin(action_functional_with_barrier_vec)
                # # breakpoint()
                # best_s_ph1 = pset_ph1.s_span[best_idx_ph1]

                # print(f"post phase1: best_idx={best_idx_ph1}, best_s={best_s_ph1}")

                # breakpoint()

                # X_post_phase1 = transformer.encode(sol[-1])
                # breakpoint()
                X_post_phase1 = transformer.encode(self.curr_min_ps_values)

                Xd_post_phase1 = np.dot(pset.D, X_post_phase1).astype(dtype=np.double, order='F')
                
                print("#"*50)
                flag_post_phase1 = aghf_ph1.aghf_wrapper.constraints_checker(X_post_phase1, Xd_post_phase1)
                print("flag_post_phase1: ", flag_post_phase1)
                
                # ipdb.set_trace()
                
                
                # breakpoint()
                # g_value_for_upper_and_lower = aghf_wrapper.get_g_value_for_upper_and_lower()
                # for i, node in enumerate(g_value_for_upper_and_lower):
                #     print(f"\nfor {i}th node:")
                #     print(node)
                # if (flag):
                #     print("All clear, no node is vilolating the state limits.\n")
                # else:
                #     print("State limits violated.\n")
                
                # g_value_for_sphere_obs = aghf_ph1.aghf_wrapper.get_g_value_for_sphere_obs()

                # print("\ncomputed g_value_for_sphere_obs matrix:\n")
                # for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
                #     print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")
                
                # ipdb.set_trace()
                
                # ipdb.set_trace()

                if flag_post_phase1:
                    print("Phase1 Success!")
                elif force_ph2:
                    print("Phase1 Failed but we are forcing Phase2!")
                else:
                    print("Phase1 failed!")
                    print("np.linalg.norm(X_init-X_post_phase1): ", np.linalg.norm(X_init-X_post_phase1))
                    sol = []
                    t_solve = DUMMY_TIMEOUT_PH1
                    type_result = ResultType.CVODE_ERROR
                    result = ResultBase(sol=sol, t_solve=t_solve, timeout=DUMMY_TIMEOUT_PH1, type_result=type_result, 
                                pset=pset, pset_ph1=pset_ph1)
                    return result    
                # if not flag_post_phase1:
                #     print("Phase1 failed!")
                #     sol = res.values.y
                #     type_result = ResultType.PHASE1FAIL
                #     result = ResultBase(sol=sol, t_solve_ph1=t_solve_ph1, timeout=DUMMY_TIMEOUT_PH1, type_result=type_result, 
                #                 pset_ph1=pset_ph1, pset=pset)
                #     return result
                # else:
                #     print("Phase1 Success!")
            except Exception as err:
                # ipdb.set_trace()

                print("exception: ", err)
                sol = []
                t_solve = DUMMY_TIMEOUT_PH1
                type_result = ResultType.CVODE_ERROR
                result = ResultBase(sol=sol, t_solve=t_solve, timeout=DUMMY_TIMEOUT_PH1, type_result=type_result, pset_ph1=pset_ph1, pset=pset)
                return result
        elif skip_ph1:
            print("Feasibility check on initial guess was skipped.")
            X_post_phase1 = X_init
            t_solve_ph1 = 0     
            sol_ph1 = []       
        else:
            print("Initial guess is feasible. Phase1 skipped!")
            X_post_phase1 = X_init
            t_solve_ph1 = 0
            sol_ph1 = [] # Fix to bug?
        
        aghf_ph2 = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian, scaling=getattr(pset, "time_scaling_factor", 1.0))
        self.curr_aghf = aghf_ph2
        X_post_phase1 = transformer.decode(X_post_phase1).reshape(-1)
        try:
            self.prev_AF = np.inf
            self.is_phase1 = False
            self.curr_pset = pset
            self.curr_truncate_s = 0
            self.curr_truncate_ps_values = None
            self.curr_truncate_AF = np.inf
            self.curr_min_s = 0
            self.curr_min_ps_values = None
            self.curr_min_AF = np.inf
            t_ini_ph2 = time.time()

            if use_jacobian:
                # breakpoint()
                res = odeint(rhsfun=aghf_ph2.rhs_pde_scikits_timescaling, tout=pset.s_span,
                             y0=X_post_phase1,
                             method=pset.method_name, max_steps=pset.max_steps,
                             atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False,
                             jacfn=aghf_ph2.jac_rhs_pde_scikits_timescaling, **self.roots)
            else:
                res = odeint(rhsfun=aghf_ph2.rhs_pde_scikits_timescaling, tout=pset.s_span,
                             y0=X_post_phase1,
                             method=pset.method_name, max_steps=pset.max_steps,
                             atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False, **self.roots)
            s_truncate_ph2 =pset.s_span[-1]
            if res.roots.t is not None:
                print(f"phase2 solver truncate at s = {res.roots.t[0]}")
                s_truncate_ph2 = res.roots.t[0]
            
            # ph2_truncate_s = self.curr_truncate_s
            # ph2_truncate_AF = self.curr_truncate_AF
            # ph2_min_s = self.curr_min_s
            # ph2_min_ps_values = self.curr_min_ps_values
            # ph2_min_AF = self.curr_min_AF
            
            # breakpoint()
            # ph2_min_s = self.curr_min_s

            # ipdb.set_trace()

            t_solve_ph2 = time.time() - t_ini_ph2
            sol = res.values.y
            type_result = ResultType.SUCCESS

            # action_functional_with_barrier_vec = self.exp_compute_along_s(dt=1e-2, sol=sol, s_span=pset.s_span, pset=pset)
            # # breakpoint()
            # best_idx_ph2 = np.argmin(action_functional_with_barrier_vec)
            # best_s_ph2 = pset.s_span[best_idx_ph2]
            # print(f"post phase2: best_idx={best_idx_ph2}, best_s={best_s_ph2}")

            X_fin = transformer.encode(self.curr_min_ps_values)
            # X_fin = transformer.encode(sol[-1])

            Xd_fin = np.dot(pset.D, X_fin).astype(dtype=np.double, order='F')
            # breakpoint()
            post_ph2_flag_obs, post_ph2_flag_state, post_ph2_flag_input, post_ph2_flag_boxes, post_ph2_stats = self.check_traj(pset, X_fin, Xd_fin)

            post_ph2_stats["ph2_truncate_s"] = self.curr_truncate_s
            post_ph2_stats["ph2_truncate_ps_values"] = self.curr_truncate_ps_values
            post_ph2_stats["ph2_truncate_AF"] = self.curr_truncate_AF
            post_ph2_stats["ph2_min_s"] = self.curr_min_s
            post_ph2_stats["ph2_min_ps_values"] = self.curr_min_ps_values
            post_ph2_stats["ph2_min_AF"] = self.curr_min_AF

            # breakpoint()
            
            # print("Flag post ph2 post_ph2_flag_boxes: ", post_ph2_flag_boxes)
            
            # ipdb.set_trace()
            
        except Exception as err:
            print("exception: ", err)
            sol = []
            t_solve = self.timeout
            type_result = ResultType.CVODE_ERROR
            post_ph2_flag_obs = False
            post_ph2_flag_state = False
            post_ph2_flag_input = False
            post_ph2_flag_boxes = False
            post_ph2_stats = {}
        
        print(f"post phase2 time solve: {t_solve_ph1 + t_solve_ph2}")
        # breakpoint()

        # ipdb.set_trace()

        result = ResultBase(sol=sol, s_truncate_ph1=s_truncate_ph1, s_truncate_ph2=s_truncate_ph2, stop_criteria_value=self.stop_criteria_value, stop_criteria_type=self.stop_criteria_type,
                            t_solve_ph1=t_solve_ph1, t_solve_ph2=t_solve_ph2, timeout=self.timeout, type_result=type_result, pset_ph1=pset_ph1, pset=pset,
                            post_ph2_flag_obs=post_ph2_flag_obs, post_ph2_flag_state=post_ph2_flag_state, 
                            post_ph2_flag_input=post_ph2_flag_input, post_ph2_flag_boxes=post_ph2_flag_boxes, post_ph2_stats=post_ph2_stats, post_ph1_stats=post_ph1_stats, sol_ph1=sol_ph1)
        
        return result
        # return result            
        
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
    
    def check_fwd_sim_traj(self, pset, q, qd, qdd, u):
        print("Checking Forward Simulated Solution: ")
        aghf_wrapper_obs = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_state = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_input = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_box = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)

        flag_obs = True
        flag_state = True
        flag_input = True
        flag_boxes = True
        
        if isinstance(pset, ParameterSetActivated):
            if pset.cons_flag[0]:
                print("Setting activated obstacle constraints")
                aghf_wrapper_obs.set_activated_obstacles(pset.obs_mat, pset.c_cons_obs, pset.k_cons_obs)
            if pset.cons_flag[1]:
                print("Setting activated state constraints")
                aghf_wrapper_state.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
            if pset.cons_flag[2]:
                print("Setting activated input constraints")
                aghf_wrapper_input.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)
            if pset.cons_flag[6]:
                aghf_wrapper_box.set_activated_box_obstacles(
                    pset.boxes.get_cpp_format("obstacle_centers"),
                    pset.boxes.get_cpp_format("obstacle_rotations"),
                    pset.boxes.get_cpp_format("obstacle_dimensions"),
                    pset.joint_spheres,
                    pset.c_cons_box,
                    pset.k_cons_box
                )
            flag_obs = aghf_wrapper_obs.constraints_checker_beta(q, qd, u, qdd)
            flag_state = aghf_wrapper_state.constraints_checker_beta(q, qd, u, qdd)
            flag_input = aghf_wrapper_input.constraints_checker_beta(q, qd, u, qdd)
            flag_boxes = aghf_wrapper_box.constraints_checker_beta(q, qd, u, qdd)
        else:
            raise("currently check_phase2_solution in run single only works for ParameterSetActivated!")
        
        if (flag_obs==True) and (flag_state==True) and (flag_input==True) and flag_boxes:
            print("The trajectory is feasible!")
        else:
            print("The trajectory VIOLATES the constraint!")
        
        return flag_obs, flag_state, flag_input, flag_boxes

    
    def check_traj(self, pset, X_fin, Xd_fin, buffer=1.0): 
        print("checking phase2 solution") 
        aghf_wrapper_obs = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_state = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_input = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, scaling_val=pset.time_scaling_factor, use_jacobian=False)
        aghf_wrapper_box = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)

        flag_obs = True
        flag_state = True
        flag_input = True
        flag_boxes = True

        if isinstance(pset, ParameterSetActivated):
            if pset.cons_flag[0]:
                print("Setting activated obstacle constraints")
                pset.obs_mat[:, 3] -= 0.05
                aghf_wrapper_obs.set_activated_obstacles(pset.obs_mat.astype(dtype=np.double, order='F'), pset.c_cons_obs, pset.k_cons_obs)
            if pset.cons_flag[1]:
                print("Setting activated state constraints")
                pset.x_lower_state = pset.x_lower_state - 0.5
                pset.x_upper_state = pset.x_upper_state + 0.5

                aghf_wrapper_state.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
            if pset.cons_flag[2]:
                print("Setting activated input constraints")
                aghf_wrapper_input.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)
            if pset.cons_flag[6]:
                aghf_wrapper_box.set_activated_box_obstacles(
                    pset.boxes.get_cpp_format("obstacle_centers"),
                    pset.boxes.get_cpp_format("obstacle_rotations"),
                    pset.boxes.get_cpp_format("obstacle_dimensions"),
                    pset.joint_spheres,
                    pset.c_cons_box,
                    pset.k_cons_box
                )                
            
            flag_obs = aghf_wrapper_obs.constraints_checker(X_fin, Xd_fin)
            flag_state = aghf_wrapper_state.constraints_checker(X_fin, Xd_fin)
            flag_input = aghf_wrapper_input.constraints_checker(X_fin, Xd_fin)
            flag_boxes = aghf_wrapper_box.constraints_checker(X_fin, Xd_fin)

            post_ph2_stats = {}

            ##################################
            # sphere obs
            g_values_obs = aghf_wrapper_obs.get_g_value_for_sphere_obs()
            max_g_obs, num_g_obs_vio, average_obs_vio = self.get_obstacle_violation_info(g_values_obs)
            
            post_ph2_stats['post_ph2_max_obs_sph_vio'] = max_g_obs
            post_ph2_stats['post_ph2_number_obs_sph_vio'] = num_g_obs_vio
            post_ph2_stats['post_ph2_average_obs_sph_vio'] = average_obs_vio
            
            ####################################
            # box obs
            g_value_box = aghf_wrapper_box.get_g_value_for_box_obs()
            max_g_box, num_g_box, average_box_vio = self.get_obstacle_violation_info(g_value_box)
            post_ph2_stats['post_ph2_max_box_obs_vio'] = max_g_box
            post_ph2_stats['post_ph2_number_box_obs_vio'] = num_g_box
            post_ph2_stats['post_ph2_average_box_obs_vio'] = average_box_vio

            ##################################
            # state
            g_values_state = aghf_wrapper_state.get_g_value_for_upper_and_lower()
            x_upper = pset.x_upper_state.reshape(-1, 1)
            x_lower = pset.x_lower_state.reshape(-1, 1)
            max_state_vio_percentage, num_state_vio, average_state_percentage = self.get_percentage_violation_info(g_values_state, x_upper, x_lower)
            post_ph2_stats['post_ph2_max_state_vio_percentage'] = max_state_vio_percentage,
            post_ph2_stats['post_ph2_number_state_vio'] =num_state_vio
            post_ph2_stats['post_ph2_average_state_vio_percentage'] = average_state_percentage

            ##################################
            # input
            g_value_input = aghf_wrapper_input.get_g_value_for_input_upper_and_lower()
            input_upper = pset.u_upper_input.reshape(-1, 1)
            input_lower = pset.u_lower_input.reshape(-1, 1)
            max_input_vio_percentage, num_input_vio, average_input_percentage = self.get_percentage_violation_info(g_value_input, input_upper, input_lower)
            post_ph2_stats['post_ph2_max_input_vio_percentage'] = max_input_vio_percentage
            post_ph2_stats['post_ph2_number_input_vio'] = num_input_vio
            post_ph2_stats['post_ph2_average_input_vio_percentage'] = average_input_percentage

            # breakpoint()
            
        else:
            print("currently check_phase2_solution in run single only works for ParameterSetActivated!")
            
        # ipdb.set_trace()
        
        if (flag_obs==True) and (flag_state==True) and (flag_input==True) and flag_boxes:
            print("The trajectory is feasible!")
        else:
            print("The trajectory VIOLATES the constraint!")
        
        # breakpoint()
        
        return flag_obs, flag_state, flag_input, flag_boxes, post_ph2_stats
    
    def get_obstacle_violation_info(self, g_values_obs):
        max_g_obs = 0
        sum_g_obs_vio = 0
        num_g_obs_vio = 0

        for i, node in enumerate(g_values_obs):
            node = node[1:, :]
            node[node < 0] = 0
            curr_max = np.max(node)
            sum_g_obs_vio += np.sum(node)
            num_g_obs_vio += np.count_nonzero(node)
            if curr_max > max_g_obs:
                max_g_obs = curr_max
        
        max_g_obs
        num_g_obs_vio

        if num_g_obs_vio == 0:
            average_obs_vio = 0
        else:
            average_obs_vio = sum_g_obs_vio / num_g_obs_vio

        return max_g_obs, num_g_obs_vio, average_obs_vio
    
    def get_percentage_violation_info(self, g_values_state, x_upper, x_lower):
        denominator = np.concatenate((x_upper, abs(x_lower)), axis=1)
        max_percentage_state = 0
        sum_percentage_state = 0
        num_percentage_state = 0
        for i, node in enumerate(g_values_state):
            node[node < 0] = 0
            curr_max = np.max(node / denominator)
            sum_percentage_state += np.sum(node / denominator)
            num_percentage_state += np.count_nonzero(node)
            if curr_max > max_percentage_state:
                max_percentage_state = curr_max
                max_i = i

        if num_percentage_state == 0:
            average_percentage_state = 0
        else:
            average_percentage_state = sum_percentage_state / num_percentage_state
        return max_percentage_state, num_percentage_state, average_percentage_state



    def run_parallel(self, max_workers=1, max_tasks=1, use_jacobian=True, debug=False, skip_ph1=False, force_ph2=False):
        """
        Solves multiple AGHFs in parallel.

        Args:
            - max_workers (int, optional): The maximum number of worker processes to use. Defaults to 1.
            - max_tasks (int, optional): The maximum number of tasks per worker. Defaults to 1.
            - use_jacobian (bool, optional): Whether to use the Jacobian in the computations. Defaults to True.
            - debug (bool, optional): If True, runs in single-threaded mode for debugging purposes. Defaults to False.
            - skip_ph1 : (bool, optional) :
            - force_ph2: bool: force phase 2
        """
        if debug:
            # for pset_ph1 in self.para
            #     for asdfasdf
                    # if p different dont run single
                    # if urdf dont match skip
            if self.parameter_sets_ph1 is None:
                for pset_ph2 in self.parameter_sets_ph2:
                    res = self.run_single(pset=pset_ph2, use_jacobian=use_jacobian, skip_ph1=skip_ph1, force_ph2=True)
                    self.store_experiment(res)
            else:
                for pset_ph1 in self.parameter_sets_ph1:
                        for pset_ph2 in self.parameter_sets_ph2:
                            if (pset_ph1.fp_urdf != pset_ph2.fp_urdf) or (pset_ph1.p != pset_ph2.p) or (pset_ph2.scenario_name != pset_ph1.scenario_name):
                                print("two psets dont match, skipped!")
                                continue
                            res = self.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=use_jacobian, skip_ph1=skip_ph1, force_ph2=True)
                            self.store_experiment(res)


            # for pset_ph1, pset_ph2 in zip(self.parameter_sets_ph1, self.parameter_sets_ph2):
            #         res = self.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=use_jacobian, skip_ph1=skip_ph1)
            #     # ipdb.set_trace()
            #         self.store_experiment(res)
        else:
            if self.parameter_sets_ph1 is None:
                with ProcessPool(max_workers=max_workers, max_tasks=max_tasks) as pool:
                    for pset_ph2 in self.parameter_sets_ph2:
                            future = pool.schedule(self.run_single, args=(pset_ph2,), 
                                                kwargs={"use_jacobian": use_jacobian, "skip_ph1": skip_ph1, "force_ph2": force_ph2}, 
                                                timeout=self.timeout)
                            callback = self.create_callback_mp(pset_ph2=pset_ph2)
                            future.add_done_callback(callback)
            else:
                with ProcessPool(max_workers=max_workers, max_tasks=max_tasks) as pool:
                    for pset_ph1 in self.parameter_sets_ph1:
                        for pset_ph2 in self.parameter_sets_ph2:
                            if (pset_ph1.fp_urdf != pset_ph2.fp_urdf) or (pset_ph1.p != pset_ph2.p) or (pset_ph2.scenario_name != pset_ph1.scenario_name):
                                # print("two psets dont match, skipped!")
                                pass
                            else:
                                future = pool.schedule(self.run_single, args=(pset_ph2,), 
                                                    kwargs={"pset_ph1": pset_ph1,"use_jacobian": use_jacobian, "skip_ph1": skip_ph1,
                                                            "force_ph2": force_ph2}, 
                                                    timeout=self.timeout)
                                callback = self.create_callback_mp(pset_ph1=pset_ph1, pset_ph2=pset_ph2) # MOdify this 
                                future.add_done_callback(callback)

    def run_seq_and_store(self, use_jacobian=True, debug=False, skip_ph1=False, 
                          force_ph2=False):
        """
        Runs a sequence of experiments using the provided parameter sets and stores the results.

        Args:
            - use_jacobian (bool, optional): Flag to indicate whether to use the Jacobian in the experiment. Defaults to True.
            - debug (bool, optional): Flag to indicate whether to run in debug mode. Defaults to False.
        """
        # for pset in self.parameter_sets:
        #     result = self.run_single(pset, use_jacobian=use_jacobian)
        #     self.store_experiment(result)
        if self.parameter_sets_ph1 is None:
            for pset_ph2 in self.parameter_sets_ph2:
                result = self.run_single(pset_ph2, use_jacobian=use_jacobian, skip_ph1=skip_ph1,
                                         force_ph2=force_ph2)
                self.store_experiment(result)
                
            

    def create_callback_mp(self, pset_ph2, pset_ph1=None):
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
                                    type_result=ResultType.TIMEOUT, pset_ph1=pset_ph1, pset=pset_ph2)
            except Exception as error:
                print("Uncaught exception when trying to access `future.result()` raised %s" % error)
                print(error)  # traceback of the function
                # print("k:", pset.k)
                # print("p: ", pset.p)
                # print("N: ", pset.N)
                # print("s_max: ", pset.s_max)
                # if hasattr(pset, 'c_cons'):
                #     print("c_cons: ", pset.c_cons)
                #     print("k_cons: ", pset.k_cons)
                result = ResultBase(sol=[], t_solve=self.timeout, timeout=self.timeout,
                                    type_result=ResultType.OTHER_ERROR, pset_ph1=pset_ph1, pset=pset_ph2)
            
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
            if pset.cons_flag[6]:
                # ipdb.set_trace()
                aghf_wrapper.set_activated_box_obstacles(
                    pset.boxes.get_cpp_format("obstacle_centers"),
                    pset.boxes.get_cpp_format("obstacle_rotations"),
                    pset.boxes.get_cpp_format("obstacle_dimensions"),
                    pset.joint_spheres,
                    pset.c_cons_box,
                    pset.k_cons_box
                )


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
            # breakpoint()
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