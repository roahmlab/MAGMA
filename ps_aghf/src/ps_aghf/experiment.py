from .aghf import Aghf
from .aghf import PostAghf
from .constants import ResultType
from .error import CustomError
from .parameter_set import ParameterSetBase
from .result import ResultBase
from .utils import save_to_pickle
from .control_extraction import compute_u_matrix_static
## newly imported:
from .cheb import Cheb
import aghf_pybind
from .parameter_set import ParameterSetBase
from .parameter_set import ParameterSetActivatedState
from .parameter_set import ParameterSetActivatedSimpleSphere
from .parameter_set import ParameterSetState
from .parameter_set import ParameterSetActivated
from .parameter_set import ParameterSetActivatedCompositeALM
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
import pinocchio as pin
import matplotlib.pyplot as plt
class Experiment:
    def __init__(self, parameter_sets_ph2, timeout, print_debug, folder_store, stop_criteria = None, parameter_sets_ph1=None):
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
        self.use_roots = False if stop_criteria is None else True

        self.stop_criteria_value = stop_criteria['value'] if stop_criteria is not None else None
        self.stop_criteria_type = stop_criteria['type'] if stop_criteria is not None else None
        self.curr_aghf = None
        self.roots = {'rootfn' : self.rootfn, 'nr_rootfns' : 1} if self.use_roots else {}
        # Phase 1 history
        self.history_s_ph1 = []
        self.history_AF_ph1 = []
        self.history_ceq_norm_ph1 = []
        self.hist_ceq_avg_norm_ph1 = []
        
        # Phase 2 history
        self.history_s_ph2 = []
        self.history_AF_ph2 = []
        self.history_ceq_norm_ph2 = []
        self.hist_ceq_avg_norm_ph2 = []
        self.is_phase1 = True
        self.curr_pset = None
        self.ph2_truncate_s = None
        self.ph2_truncate_AF = None
        self.captured = False
        self.curr_min_AF = np.inf
        self.curr_min_s = 0
        self.curr_min_ps_values = None
        self.curr_truncate_ps_values = None
        self.model = pin.buildModelFromUrdf(parameter_sets_ph2[0].fp_urdf)
        self.history_s = []
        self.history_AF = []
        self.history_ceq_norm = []
        self.hist_ceq_avg_norm = []

    def reset_history(self):
        """Reset current history lists for a new phase"""
        self.history_s = []
        self.history_AF = []
        self.history_ceq_norm = []
        self.hist_ceq_avg_norm = []
        self.curr_min_s = 0.0
        self.curr_min_AF = float('inf')
        self.curr_min_ps_values = None
        self.curr_truncate_s = None
        self.curr_truncate_AF = None
        self.curr_truncate_ps_values = None

    def save_phase1_history(self):
        """Save current history as Phase 1 history"""
        self.history_s_ph1 = self.history_s.copy()
        self.history_AF_ph1 = self.history_AF.copy()
        self.history_ceq_norm_ph1 = self.history_ceq_norm.copy()
        self.hist_ceq_avg_norm_ph1 = self.hist_ceq_avg_norm.copy()

    def save_phase2_history(self):
        """Save current history as Phase 2 history"""
        self.history_s_ph2 = self.history_s.copy()
        self.history_AF_ph2 = self.history_AF.copy()
        self.history_ceq_norm_ph2 = self.history_ceq_norm.copy()
        self.hist_ceq_avg_norm_ph2 = self.hist_ceq_avg_norm.copy()
    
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
            # 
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
                # 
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

    def plot_constraint_evolution(self, s_values, max_g_evolution):
        """
        Plot how maximum constraint violations evolve during ALM integration
        """
        plt.figure(figsize=(15, 10))
        # Plot individual constraint types
        plt.subplot(2, 1, 1)
        
        if np.any(max_g_evolution['state_limits']):
            plt.semilogy(s_values, np.maximum(max_g_evolution['state_limits'], 1e-12), 
                        'b-', linewidth=2, label='State limits', marker='o')
        if np.any(max_g_evolution['input_limits']):
            plt.semilogy(s_values, np.maximum(max_g_evolution['input_limits'], 1e-12), 
                        'g-', linewidth=2, label='Input limits', marker='s')
        if np.any(max_g_evolution['box_obstacles']):
            plt.semilogy(s_values, np.maximum(max_g_evolution['box_obstacles'], 1e-12), 
                        'r-', linewidth=2, label='Box obstacles', marker='^')
        
        plt.axhline(y=0, color='red', linestyle='--', alpha=0.7, label='Feasible region (g ≤ 0)')
        plt.xlabel('Integration parameter s')
        plt.ylabel('max(g) - Individual constraints')
        plt.title('Constraint Violation Evolution During ALM Integration')
        plt.legend()
        plt.grid(True, alpha=0.3)
        # Plot overall maximum
        plt.subplot(2, 1, 2)
        plt.semilogy(s_values, np.maximum(max_g_evolution['overall'], 1e-12), 
                    'k-', linewidth=3, label='Overall max(g)', marker='D')
        plt.axhline(y=0, color='red', linestyle='--', alpha=0.7, label='Feasible region (g ≤ 0)')
        plt.xlabel('Integration parameter s')
        plt.ylabel('max(g) - Overall')
        plt.title('Overall Maximum Constraint Violation')
        plt.legend()
        plt.grid(True, alpha=0.3)

        plt.tight_layout()
        plt.savefig('constraint_violation_evolution_ALM.png', dpi=300, bbox_inches='tight')
        

        # Print summary statistics
        print(f"\nConstraint violation summary:")
        print(f"Initial max(g): {max_g_evolution['overall'][0]:.3e}")
        print(f"Final max(g): {max_g_evolution['overall'][-1]:.3e}")
        print(f"Maximum max(g) during integration: {np.max(max_g_evolution['overall']):.3e}")
        print(f"Minimum max(g) during integration: {np.min(max_g_evolution['overall']):.3e}")
    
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
    

    def get_detailed_constraint_analysis(self, pset, X_curr, Xd_curr):
        """
        Extract detailed constraint violation analysis
        Returns all the metrics you want to track
        """
        if not isinstance(pset, ParameterSetActivatedCompositeALM):
            return {
                'max_g_obs': 0, 'num_g_obs_vio': 0, 'average_obs_vio': 0,
                'max_g_box': 0, 'num_g_box': 0, 'average_box_vio': 0,
                'max_percentage_state': 0, 'num_percentage_state': 0, 'sum_percentage_state': 0,
                'max_g_input': 0, 'num_g_input': 0, 'average_input_vio': 0
            }
        
        # Create wrappers (same as before)
        aghf_wrapper_obs = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_state = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_input = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_box = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        
        aghf_wrapper_obs.create_composite_ALM_constraints()
        aghf_wrapper_state.create_composite_ALM_constraints()
        aghf_wrapper_input.create_composite_ALM_constraints()
        aghf_wrapper_box.create_composite_ALM_constraints()
        
        has_obs = False
        has_state = False
        has_input = False
        has_boxes = False
        x_lower_orig = None
        x_upper_orig = None
        
        # Add constraints to wrappers
        for constraint in pset.constraint_list:
            if constraint["type"] == "input":
                aghf_wrapper_input.add_input_constraints_to_composite(
                    constraint["u_lower"], constraint["u_upper"],
                    constraint["c_cons_input"], constraint["k_cons_input"]
                )
                has_input = True
            elif constraint["type"] == "state":
                x_lower_orig = constraint["x_lower"].copy()
                x_upper_orig = constraint["x_upper"].copy()
                aghf_wrapper_state.add_state_constraints_to_composite(
                    constraint["x_lower"], constraint["x_upper"], 
                    constraint["c_cons_state"], constraint["k_cons_state"]
                )
                has_state = True
            elif constraint["type"] == "obstacles":
                aghf_wrapper_obs.add_obstacle_constraints_to_composite(
                    constraint["obstacles_info"],
                    constraint["c_cons_obs"], constraint["k_cons_obs"]
                )
                has_obs = True
            elif constraint["type"] == "boxes":
                boxes_data = constraint["boxes_data"]
                joint_radii = constraint["joint_radii"]
                box_centers, box_orientations, box_sizes, joint_radii_cpp = \
                    boxes_data.get_box_constraint_format(joint_radii)
                
                aghf_wrapper_box.add_box_constraints_to_composite(
                    box_centers, box_orientations, box_sizes, joint_radii_cpp,
                    constraint["c_cons_boxes"], constraint["k_cons_boxes"]
                )
                has_boxes = True
        
        # Run constraint checkers
        if has_obs:
            aghf_wrapper_obs.constraints_checker(X_curr, Xd_curr)
        if has_state:
            aghf_wrapper_state.constraints_checker(X_curr, Xd_curr)
        if has_input:
            aghf_wrapper_input.constraints_checker(X_curr, Xd_curr)
        if has_boxes:
            aghf_wrapper_box.constraints_checker(X_curr, Xd_curr)
        
        # Initialize results
        results = {
            'max_g_obs': 0, 'num_g_obs_vio': 0, 'average_obs_vio': 0,
            'max_g_box': 0, 'num_g_box': 0, 'average_box_vio': 0,
            'max_percentage_state': 0, 'num_percentage_state': 0, 'sum_percentage_state': 0,
            'max_g_input': 0, 'num_g_input': 0, 'average_input_vio': 0
        }
        #
        # Analyze obstacle violations
        if has_obs:
            g_values_obs = aghf_wrapper_obs.get_g_value_for_sphere_obs()
            results['max_g_obs'], results['num_g_obs_vio'], results['average_obs_vio'] = \
                self.get_obstacle_violation_info(g_values_obs)
        #
        # Analyze box violations
        if has_boxes:
            g_value_box = aghf_wrapper_box.get_g_value_for_box_obs()
            results['max_g_box'], results['num_g_box'], results['average_box_vio'] = \
                self.get_obstacle_violation_info(g_value_box)
        
        # Analyze state violations (detailed percentage analysis)
        if has_state and x_upper_orig is not None and x_lower_orig is not None:
            g_values_state = aghf_wrapper_state.get_g_value_for_upper_and_lower()
            x_upper = x_upper_orig.reshape(-1, 1)
            x_lower = x_lower_orig.reshape(-1, 1)
            denominator = np.concatenate((x_upper, abs(x_lower)), axis=1)
            
            max_percentage_state = 0
            sum_percentage_state = 0
            num_percentage_state = 0
            
            for i, node in enumerate(g_values_state):
                node_positive = node.copy()
                node_positive[node_positive < 0] = 0  # Only consider violations (g > 0)
                
                # Avoid division by zero
                safe_denominator = np.where(denominator == 0, 1e-10, denominator)
                curr_percentage = node_positive / safe_denominator
                
                curr_max = np.max(curr_percentage)
                sum_percentage_state += np.sum(curr_percentage)
                num_percentage_state += np.count_nonzero(node_positive)
                
                if curr_max > max_percentage_state:
                    max_percentage_state = curr_max
            
            results['max_percentage_state'] = max_percentage_state
            results['sum_percentage_state'] = sum_percentage_state
            results['num_percentage_state'] = num_percentage_state
        
        # Analyze input violations 
        if has_input:
            # g_values_input = aghf_wrapper_input.get_g_value_for_input_upper_and_lower()
            # Implement input analysis similar to obstacles when needed
            pass
        
        return results
    
    

    def compute_detailed_constraint_evolution(self, sol, s_values, dims, pset, transformer, phase_name):
        """
        Compute detailed constraint evolution for ini and fin
        """
        detailed_metrics = {
            'ini': {}, 'fin': {}
        }
        
        # Analyze initial trajectory (index 0)
        current_solution_ini = sol[0].reshape(-1, 1)
        current_states_ini = current_solution_ini[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
        X_ini = transformer.encode(current_states_ini)
        Xd_ini = np.dot(pset.D, X_ini).astype(dtype=np.double, order='F')
        #
        detailed_metrics['ini'] = self.get_detailed_constraint_analysis(pset, X_ini, Xd_ini)
        
        # Analyze final trajectory (index -1)  
        current_solution_fin = sol[-1].reshape(-1, 1)
        current_states_fin = current_solution_fin[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
        X_fin = transformer.encode(current_states_fin)
        Xd_fin = np.dot(pset.D, X_fin).astype(dtype=np.double, order='F')
        #
        detailed_metrics['fin'] = self.get_detailed_constraint_analysis(pset, X_fin, Xd_fin)
        
        #print(f"\n{phase_name} Detailed Constraint Analysis:")
        # print(f"  INITIAL - max_g_box: {detailed_metrics['ini']['max_g_box']:.3e}, "
        #     f"num_g_box: {detailed_metrics['ini']['num_g_box']}, "
        #     f"max_percentage_state: {detailed_metrics['ini']['max_percentage_state']:.3e}")
        # print(f"  FINAL   - max_g_box: {detailed_metrics['fin']['max_g_box']:.3e}, "
        #     f"num_g_box: {detailed_metrics['fin']['num_g_box']}, "
        #     f"max_percentage_state: {detailed_metrics['fin']['max_percentage_state']:.3e}")
        
        return detailed_metrics
    

    def get_constraint_violations(self, pset, X_fin, Xd_fin):
        """
        Extract actual constraint violation values using the C++ API
        """
        if isinstance(pset, ParameterSetActivatedCompositeALM):
            # Create wrapper for constraint checking
            aghf_wrapper_obs = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_state = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_input = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_box = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_obs.create_composite_ALM_constraints()
            aghf_wrapper_state.create_composite_ALM_constraints()
            aghf_wrapper_input.create_composite_ALM_constraints()
            aghf_wrapper_box.create_composite_ALM_constraints()
           
            for constraint in pset.constraint_list:
                if constraint["type"] == "input":
                    
                    aghf_wrapper_input.add_input_constraints_to_composite(
                        constraint["u_lower"], constraint["u_upper"],
                        constraint["c_cons_input"], constraint["k_cons_input"]
                    )
                    has_input = True
                elif constraint["type"] == "state":
                    x_lower_orig = constraint["x_lower"].copy()
                    x_upper_orig = constraint["x_upper"].copy()
                    aghf_wrapper_state.add_state_constraints_to_composite(
                        constraint["x_lower"], constraint["x_upper"], 
                        constraint["c_cons_state"], constraint["k_cons_state"]
                    )
                    has_state = True
                elif constraint["type"] == "obstacles":
                    obstacles_info = constraint["obstacles_info"].copy(order='F')
                    #obstacles_info[:, -1] -= 0.00
                    aghf_wrapper_obs.add_obstacle_constraints_to_composite(
                        obstacles_info,
                        constraint["c_cons_obs"], constraint["k_cons_obs"]
                    )
                    has_obs = True
                elif constraint["type"] == "boxes":
                    boxes_data = constraint["boxes_data"]
                    joint_radii = constraint["joint_radii"]
                    box_centers, box_orientations, box_sizes, joint_radii_cpp = \
                        boxes_data.get_box_constraint_format(joint_radii)
                    
                    aghf_wrapper_box.add_box_constraints_to_composite(
                        box_centers, box_orientations, box_sizes, joint_radii_cpp,
                        constraint["c_cons_boxes"], constraint["k_cons_boxes"]
                    )
                    has_boxes = True
            #
            # First call constraints_checker to compute the violations
            flag_obs = aghf_wrapper_obs.constraints_checker(X_fin, Xd_fin)
            #
            flag_state = aghf_wrapper_state.constraints_checker(X_fin, Xd_fin)
            #
            flag_input = aghf_wrapper_input.constraints_checker(X_fin, Xd_fin)
            flag_boxes = aghf_wrapper_box.constraints_checker(X_fin, Xd_fin)
            
            # Then get the actual violation values
            state_violations, input_violations, box_violations = aghf_wrapper_input.get_constraint_violations()
            g_values_obs = aghf_wrapper_obs.get_g_value_for_sphere_obs()
            max_g_obs, num_g_obs_vio, average_obs_vio = self.get_obstacle_violation_info(g_values_obs)
            
            g_values_box = aghf_wrapper_box.get_g_value_for_box_obs()
            max_g_box, num_g_box, average_box_vio = self.get_obstacle_violation_info(g_values_box)
            
            g_values_state = aghf_wrapper_state.get_g_value_for_upper_and_lower()
            # x_upper = x_upper_orig.reshape(-1, 1)
            # x_lower = x_lower_orig.reshape(-1, 1)
            # denominator = np.concatenate((x_upper, abs(x_lower)), axis=1)
            # max_percentage_state = 0
            # sum_percentage_state = 0
            # num_percentage_state = 0
            # i = 0
            # for i, node in enumerate(g_values_state):
            #     node[node < 0] = 0
            #     curr_max = np.max(node / denominator)
            #     sum_percentage_state += np.sum(node / denominator)
            #     num_percentage_state += np.count_nonzero(node)
            #     if curr_max > max_percentage_state:
            #         max_percentage_state = curr_max
            #         max_i = i
            #
            # Extract maximum violations for each constraint type
            g_state = []
            g_input = []
            g_boxes = []
            g_obs = []
            #
            for sph_matrix in g_values_obs:
               
                max_violation = np.max(sph_matrix)
                
                if max_violation > 0:
                    g_obs.append(max_violation)
            
            #
            # Process state violations
            #
            if len(g_values_state)>0:

                for state_matrix in g_values_state:  # One matrix per time step
                    
                    max_violation = np.max(state_matrix)
                    if max_violation > 0:
                        g_state.append(max_violation)
            else:
                print("g_values_state is empty, skipping processing")
           
            # Process input violations  
            for input_matrix in input_violations:  # One matrix per time step
                max_violation = np.max(input_matrix)
                if max_violation > 0:
                    g_input.append(max_violation)
                  
            # Process box violations
            if len(g_values_box)>0:
                for box_matrix in g_values_box:  # One matrix per time step
                    max_violation = np.max(box_matrix)
                    if max_violation > 0:
                        g_boxes.append(max_violation)
            else:
                print("g_values_box is empty, skipping processing")
            #
            return (np.array(g_obs), np.array(g_state), np.array(g_input), np.array(g_boxes))
       
        else:
            return (np.array([]), np.array([]), np.array([]), np.array([]))


    
    def get_constraint_violations123(self, pset, X_fin, Xd_fin):

        if isinstance(pset, ParameterSetActivatedCompositeALM):
            q = X_fin.T.astype(dtype=np.double, order='F')  # Transpose to get correct shape
            qd = Xd_fin.T.astype(dtype=np.double, order='F')
            qdd_fake = (qd * 0.0).astype(dtype=np.double, order='F')

            #U_sol = np.zeros((pset.m, q.shape[1])).astype(dtype=np.double, order='F')

            # Create separate wrappers for each constraint type
            aghf_wrapper_obs = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, 
                                                            pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_state = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, 
                                                            pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_input = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, 
                                                            pset.D, pset.D2, use_jacobian=False)
            aghf_wrapper_box = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, 
                                                            pset.D, pset.D2, use_jacobian=False)
            
            aghf_wrapper_obs.create_composite_ALM_constraints()
            aghf_wrapper_state.create_composite_ALM_constraints()
            aghf_wrapper_input.create_composite_ALM_constraints()
            aghf_wrapper_box.create_composite_ALM_constraints()

            # Track which constraint types are present and add constraints to respective wrappers
            has_obs = False
            has_state = False
            has_input = False
            has_boxes = False
            for constraint in pset.constraint_list:
                if constraint["type"] == "input":
                    aghf_wrapper_input.add_input_constraints_to_composite(
                    constraint["u_lower"], constraint["u_upper"],
                    constraint["c_cons_input"], constraint["k_cons_input"]
                )
                    has_input = True
                elif constraint["type"] == "state":
                    aghf_wrapper_state.add_state_constraints_to_composite(
                        constraint["x_lower"], constraint["x_upper"], 
                        constraint["c_cons_state"], constraint["k_cons_state"]
                    )
                    has_state = True
                elif constraint["type"] == "obstacles":
                    aghf_wrapper_obs.add_obstacle_constraints_to_composite(
                        constraint["obstacles_info"],
                        constraint["c_cons_obs"], constraint["k_cons_obs"]
                    )
                    has_obs = True
                elif constraint["type"] == "boxes":
                    boxes_data = constraint["boxes_data"]
                    joint_radii = constraint["joint_radii"]
                    box_centers, box_orientations, box_sizes, joint_radii_cpp = \
                        boxes_data.get_box_constraint_format(joint_radii)
                    
                    aghf_wrapper_box.add_box_constraints_to_composite(
                        box_centers, box_orientations, box_sizes, joint_radii_cpp,
                        constraint["c_cons_boxes"], constraint["k_cons_boxes"]
                    )
                    has_boxes = True
            
            # Run constraint checkers
            if has_obs:
                aghf_wrapper_obs.constraints_checker_beta(q, qd, U_sol, qdd_fake)
            if has_state:
                aghf_wrapper_state.constraints_checker_beta(q, qd, U_sol, qdd_fake)
            if has_input:
                aghf_wrapper_input.constraints_checker_beta(q, qd, U_sol, qdd_fake)
            if has_boxes:
                aghf_wrapper_box.constraints_checker_beta(q, qd, U_sol, qdd_fake)
            violation_results = {}

            # Obstacle violations (sphere)
            if has_obs:
                g_values_obs = aghf_wrapper_obs.get_g_value_for_sphere_obs()
                max_g_obs, num_g_obs, avg_g_obs = self.get_obstacle_violation_info(g_values_obs)
                violation_results['obs'] = {
                    'max': max_g_obs,
                    'num': num_g_obs,
                    'avg': avg_g_obs
                }
            else:
                violation_results['obs'] = {'max': 0, 'num': 0, 'avg': 0}

            if has_state:
                g_values_state = aghf_wrapper_state.get_g_value_for_upper_and_lower()
                # Find the corresponding state constraint to get bounds
                state_constraint = next((c for c in pset.constraint_list if c["type"] == "state"), None)
                if state_constraint:
                    x_upper = state_constraint["x_upper"].reshape(-1, 1)
                    x_lower = state_constraint["x_lower"].reshape(-1, 1)
                    denominator = np.concatenate((x_upper, abs(x_lower)), axis=1)
                    max_percentage_state = 0
                    sum_percentage_state = 0
                    num_percentage_state = 0
                    for node in g_values_state:
                        node[node < 0] = 0
                        curr_max = np.max(node / denominator)
                        sum_percentage_state += np.sum(node / denominator)
                        num_percentage_state += np.count_nonzero(node)
                        if curr_max > max_percentage_state:
                            max_percentage_state = curr_max
                    
                    avg_percentage_state = sum_percentage_state / num_percentage_state if num_percentage_state > 0 else 0
                
                    violation_results['state'] = {
                    'max': max_percentage_state,
                    'num': num_percentage_state,
                    'avg': avg_percentage_state
                    }
                else:
                    violation_results['state'] = {'max': 0, 'num': 0, 'avg': 0}
            else:
                violation_results['state'] = {'max': 0, 'num': 0, 'avg': 0}
            
            violation_results['input'] = {'max': 0, 'num': 0, 'avg': 0}
            # Box violations
            if has_boxes:
                g_value_box = aghf_wrapper_box.get_g_value_for_box_obs()
                max_g_box, num_g_box, avg_g_box = self.get_obstacle_violation_info(g_value_box)
                violation_results['boxes'] = {
                    'max': max_g_box,
                    'num': num_g_box,
                    'avg': avg_g_box
                }
            else:
                violation_results['boxes'] = {'max': 0, 'num': 0, 'avg': 0}

            violation_results['input'] = {'max': 0, 'num': 0, 'avg': 0}

            g_obs = np.array([violation_results['obs']['max'], 
                         violation_results['obs']['num'], 
                         violation_results['obs']['avg']]) if violation_results['obs']['max'] > 0 else np.array([])
        
            g_state = np.array([violation_results['state']['max'], 
                            violation_results['state']['num'], 
                            violation_results['state']['avg']]) if violation_results['state']['max'] > 0 else np.array([])
            
            g_input = np.array([violation_results['input']['max'], 
                            violation_results['input']['num'], 
                            violation_results['input']['avg']]) if violation_results['input']['max'] > 0 else np.array([])
            
            g_boxes = np.array([violation_results['boxes']['max'], 
                            violation_results['boxes']['num'], 
                            violation_results['boxes']['avg']]) if violation_results['boxes']['max'] > 0 else np.array([])

            return (g_obs, g_state, g_input, g_boxes)
        else:
            return (np.array([]), np.array([]), np.array([]), np.array([]))



                

    
    def run_ALM(self,pset,mode="ALM",use_jacobian=False,return_separate_results=False):
        print(f"Starting augmented lagrangian solver")
        # if not hasattr(pset, 'c_cons') or not hasattr(pset, 'k_cons'):
        #     raise ValueError("Parameter set must be ALM-compatible with c_cons and k_cons")
        dims=pset.get_dimensions()
        print(f"ALM dimensions: {dims}")
        try:
            aghf_alm = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian, 
                        scaling=getattr(pset, "time_scaling_factor", 1.0))
            print(f"ALM solver initialized")
        except Exception as e:
            print(f"Failed to initialize ALM solver: {e}")
            sol = []
            t_solve = 0.0
            type_result = ResultType.CVODE_ERROR
            result = ResultBase(sol=sol, t_solve=t_solve, timeout=self.timeout, 
                            type_result=type_result, pset=pset)
            return result
        
        # Get initial conditions (includes states + multipliers)
        y0_alm = pset.init_ps_values.reshape(-1)
        #
        print(f"Initial conditions shape: {y0_alm.shape}")
        print(f"Expected total dimension: {dims['total_dim'] * (pset.p-1)}")
        if y0_alm.shape[0] != dims['total_dim'] * (pset.p-1):
            raise ValueError(f"Initial conditions dimension {y0_alm.shape[0]} "
                        f"doesn't match expected {dims['total_dim'] * pset.p}")
        print(f"Checking initial guess feasibility")
        y0_check = y0_alm.reshape(-1,1)
        initial_states = y0_check[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
        transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf)
        X_fin_init = transformer.encode(initial_states)
        Xd_fin_init = np.dot(pset.D, X_fin_init).astype(dtype=np.double, order='F')
        post_alm_flag_obs, post_alm_flag_state, post_alm_flag_input, post_alm_flag_boxes = \
                self.check_traj(pset, X_fin_init, Xd_fin_init)
        
        #SOLVE!
        try:
            t_ini = time.time()
            #put this thing in an if-else if jacobians are coming
            
            res = odeint(rhsfun=aghf_alm.rhs_pde_scikits_timescaling_ALM, 
                        tout=pset.s_span,
                        y0=y0_alm,
                        method=pset.method_name, max_steps=pset.max_steps,
                        atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False,
                        )
            t_solve = time.time() - t_ini
            sol = res.values.y
            type_result = ResultType.SUCCESS
            print(f"ALM integration completed in {t_solve:.2f} seconds")
            print(f"Solution shape: {sol.shape}")
            
            s_values = res.values.t
            max_g_evolution = {
                'state_limits': [],
                'input_limits': [], 
                'box_obstacles': [],
                'overall': []
            }
            print("Computing constraint violations over integration path...")
            # Sample every 5th point to avoid too much computation
            
            sample_indices = np.arange(0, len(s_values), 1)
            if sample_indices[-1] != len(s_values) - 1:
                sample_indices = np.append(sample_indices, len(s_values) - 1)
            for idx, i in enumerate(sample_indices):
                if idx % 2 == 0:  # Print progress
                    print(f"Processing step {idx+1}/{len(sample_indices)}")
                current_solution = sol[i].reshape(-1, 1)
                current_states = current_solution[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
                # Transform to physical coordinates
                X_curr = transformer.encode(current_states)
                Xd_curr = np.dot(pset.D, X_curr).astype(dtype=np.double, order='F')
                g_obs, g_state, g_input, g_boxes = self.get_constraint_violations123(pset, X_curr, Xd_curr)
                # Store maximum violations
                if len(g_obs) > 0:
                    max_obs, num_obs, avg_obs = g_obs[0], g_obs[1], g_obs[2]
                else:
                    max_obs, num_obs, avg_obs = 0, 0, 0

                if len(g_state) > 0:
                    max_state, num_state, avg_state = g_state[0], g_state[1], g_state[2]
                else:
                    max_state, num_state, avg_state = 0, 0, 0
            
            self.plot_constraint_evolution(s_values[sample_indices], max_g_evolution)
            # Extract final solution for analysis
            # transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf)
            #
            # Final solution includes both states and multipliers
            final_solution = sol[-1].reshape(-1, 1)  # [total_dim * p, 1]
            
            #Extract states for constraint checking
            final_states = final_solution[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
            X_fin = transformer.encode(final_states)
            Xd_fin = np.dot(pset.D, X_fin).astype(dtype=np.double, order='F')
            post_alm_flag_obs, post_alm_flag_state, post_alm_flag_input, post_alm_flag_boxes = \
                self.check_traj(pset, X_fin, Xd_fin)
            # Extract final multipliers for analysis
            final_matrix = final_solution.reshape(dims['total_dim'], pset.p - 1)
            states_fin, mu_fin = pset.extract_states_and_multipliers(final_matrix)
            print(f"Final multiplier range: [{np.min(mu_fin):.3e}, {np.max(mu_fin):.3e}]")
            # Log constraint satisfaction
            # constraint_flags = {
            # 'obstacles': post_alm_flag_obs,
            # 'state_limits': post_alm_flag_state, 
            # 'input_limits': post_alm_flag_input,
            # 'box_obstacles': post_alm_flag_boxes
            #  }
            # print(f"Final constraint satisfaction: {constraint_flags}")

        except  Exception as err:
            print(f" In experiment.py, ALM integration failed: {err}")
            sol = []
            t_solve = self.timeout
            type_result = ResultType.CVODE_ERROR
            post_alm_flag_obs = False
            post_alm_flag_state = False  
            post_alm_flag_input = False
            post_alm_flag_boxes = False

        result_full = ResultBase(
        sol=sol, 
        t_solve=t_solve,  # Single phase, so total time
        timeout=self.timeout,
        type_result=type_result, 
        pset=pset,
        # ALM-specific flags
        post_ph2_flag_obs=post_alm_flag_obs,
        post_ph2_flag_state=post_alm_flag_state, 
        post_ph2_flag_input=post_alm_flag_input,
        post_ph2_flag_boxes=post_alm_flag_boxes
        )

        if return_separate_results:
            # Extract states-only and multipliers-only solutions
            if len(sol) > 0:  # Only if we have a successful solution
                states_sol = sol[:, :dims['n_states'] * (pset.p-1)]
                multipliers_sol = sol[:, dims['n_states'] * (pset.p-1):]
                
                # Create states-only result
                result_states = ResultBase(
                    sol=states_sol,
                    t_solve=t_solve,
                    timeout=self.timeout,
                    type_result=type_result,
                    pset=pset,
                    post_ph2_flag_obs=post_alm_flag_obs,
                    post_ph2_flag_state=post_alm_flag_state,
                    post_ph2_flag_input=post_alm_flag_input,
                    post_ph2_flag_boxes=post_alm_flag_boxes
                )
                #self.store_experiment(result_states)
                
                # Create multipliers-only result
                result_multipliers = ResultBase(
                    sol=multipliers_sol,
                    t_solve=t_solve,
                    timeout=self.timeout,
                    type_result=type_result,
                    pset=pset,
                    post_ph2_flag_obs=post_alm_flag_obs,
                    post_ph2_flag_state=post_alm_flag_state,
                    post_ph2_flag_input=post_alm_flag_input,
                    post_ph2_flag_boxes=post_alm_flag_boxes
                )
                
                return result_states, result_multipliers
            else:
                # If no solution, return the same error result for both
                return result_full, result_full
    
        return result_full



    def rootfn(self, s ,ps_values, g, user_data=None):
        try:
            #if self.is_phase1 != "phase1":
            interior_nodes = self.curr_pset.p -1
            n_states = 2 * self.curr_pset.N
            
            n_states_flat = interior_nodes * n_states 
            # ps_values_mu = ps_values[n_states_flat:]
            # ps_values_states = ps_values[:n_states_flat]
            #mu_e, dmu_e, ddmu_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf = self.curr_aghf.get_mu_dmu_ddmu_evol(ps_values_mu.reshape(-1,1))
            dims = self.curr_pset.get_dimensions()

            if self.curr_pset.use_interpolation:
                # Strip interpolation multipliers for action functional computation
                n_mu_cheby_flat = dims['n_multipliers'] * interior_nodes
                ps_values_states = ps_values[:n_states_flat]
                ps_values_mu_cheby = ps_values[n_states_flat:n_states_flat + n_mu_cheby_flat]
                ps_values_mu_interp = ps_values[n_states_flat + n_mu_cheby_flat:]  # Extract interp multipliers
            else:
                # Original behavior
                ps_values_states = ps_values[:n_states_flat]
                ps_values_mu_cheby = ps_values[n_states_flat:]
                ps_values_mu_interp = None
            
            # Xi_e_ini, dXi_e_ini, ddXi_e_ini, X0_dX0_ddX0_ini, Xf_dXf_ddXf_ini = self.curr_aghf.get_Xi_dXi_ddXi_evol(ps_values_states)
            # mu_e_ini, dmu_e_ini, ddmu_e_ini, mu0_dmu0_ddmu0_ini, muf_dmuf_ddmuf_ini = self.curr_aghf.get_mu_dmu_ddmu_evol(ps_values_mu_cheby.reshape(-1,1))

            # d_ps_values_ds_ini = self.curr_aghf.compute_d_ps_values_ds(Xi_e_ini, mu_e_ini, dXi_e_ini, ddXi_e_ini, X0_dX0_ddX0_ini, Xf_dXf_ddXf_ini)
            # norm_dps_values_ds_ini = np.linalg.norm(d_ps_values_ds_ini, ord=np.inf)
            # if self.is_phase1 == "phase1":
            #     _, _, curr_AF = self.curr_aghf.get_action_functional_with_ALM(
            #                 ps_values_states, ps_values_mu_cheby, 1e-2,self.is_phase1,ps_values_mu_interp
            #             )
            # else:
            #     _, _, curr_AF = self.curr_aghf.get_action_functional_with_ALM(
            #                 ps_values_states, ps_values_mu_cheby, 1e-2,self.is_phase1,ps_values_mu_interp
            #             )
            
            _, _, curr_AF = self.curr_aghf.get_action_functional_with_ALM(
                            ps_values_states, ps_values_mu_cheby, 1e-2,self.is_phase1,ps_values_mu_interp
                        )
            #ipdb.set_trace()
            Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.curr_aghf.get_Xi_dXi_ddXi_evol(ps_values_states.reshape(-1,1))
            self.history_s.append(s)
            self.history_AF.append(curr_AF)
        
            #mu_e, dmu_e, ddmu_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf = self.get_mu_dmu_ddmu_evol(ps_values_mu_only.reshape(-1,1))
            mu_cheby_e, dmu_cheby_e, ddmu_cheby_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf = self.curr_aghf.get_mu_dmu_ddmu_evol(
            ps_values_mu_cheby.reshape(-1, 1))
            #Comment these out to have better solve times
            ceq_norms = []
            # for k in range(Xi_e.shape[0]):  # over the 6 INTERNAL nodes
            #     x_k  = Xi_e[k, :]        # shape (state_dim,)
            #     xd_k = dXi_e[k, :]       # shape (state_dim,)
            #     mu_k = mu_cheby_e[k, :]  # same length as x_k ideally

            #     # reshape to (m, 1) as required by the pybind signature
            #     x_k  = x_k.reshape(-1, 1)
            #     xd_k = xd_k.reshape(-1, 1)
            #     mu_k = mu_k.reshape(-1, 1)

            #     ceq = self.curr_aghf.aghf_wrapper.what_ceq(x_k, xd_k, mu_k)
                
            #     ceq_norms.append(np.linalg.norm(ceq))
            #     # print(f"In Python, we have ceq : {ceq}")
            #     # 
            
            #cd
            #print(f"At s = {s}, max_ceq = {np.max(ceq_norms)}, curr_AF={curr_AF}")
            # self.history_ceq_norm.append(np.max(ceq_norms)) #store one val 
            # self.hist_ceq_avg_norm.append(np.mean(ceq_norms))
            
            #print(f"curr_AF={curr_AF} at s={s}, with curr_min_AF={self.curr_min_AF}")
           
            #print(f"curr_AF={curr_AF} at s={s}, with mu_e max equal to {np.max(mu_e)} and mu_e min equal to {np.min(mu_e)}")
            #ipdb.set_trace()
            #if AF encounter a flat

            # if self.curr_min_AF == 0.0:
            #     self.curr_min_AF = 1e-10
            if s - self.curr_min_s > 2.5 and abs(self.curr_min_AF - curr_AF) / curr_AF < 0.025:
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
            #if AF increase by RHS percent from the most recent minumum
            elif (curr_AF - self.curr_min_AF) / self.curr_min_AF > 0.2:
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
        except Exception as e:
            print(f"Error in rootfn at s={s}: {e}")
            g[0] = -1.0  # Stop integration on error

    def _strip_interpolation_multipliers(self, sol, pset):
        """Remove interpolation multipliers from solution for post-processing
        
        Args:
            sol: full solution array with shape (n_timesteps, total_dim_flat)
            pset: parameter set
        
        Returns:
            sol_stripped: solution with only [states; mu_cheby], shape (n_timesteps, n_states_flat + n_mu_cheby_flat)
        """
        if not pset.use_interpolation:
            return sol  # Nothing to strip
        
        dims = pset.get_dimensions()
        interior_nodes = pset.p - 1
        n_states_flat = dims['n_states'] * interior_nodes
        n_mu_cheby_flat = dims['n_multipliers'] * interior_nodes
        
        # Extract only states and Chebyshev multipliers
        sol_stripped = sol[:, :n_states_flat + n_mu_cheby_flat]
        
        print(f"Stripped interpolation multipliers: {sol.shape} -> {sol_stripped.shape}")
        
        return sol_stripped
    
    def plot_ceq_and_af(self, filename, phase=None):
        """
        Plot integration history and save to file.
        
        Args:
            filename: Output filename (without extension)
            phase: 'ph1', 'ph2', or None (uses current history)
        """
        # Select which history to plot
        if phase == 'ph1':
            history_s = self.history_s_ph1
            history_AF = self.history_AF_ph1
            history_ceq_norm = self.history_ceq_norm_ph1
            hist_ceq_avg_norm = self.hist_ceq_avg_norm_ph1
            title_suffix = " (Phase 1)"
        elif phase == 'ph2':
            history_s = self.history_s_ph2
            history_AF = self.history_AF_ph2
            history_ceq_norm = self.history_ceq_norm_ph2
            hist_ceq_avg_norm = self.hist_ceq_avg_norm_ph2
            title_suffix = " (Phase 2)"
        else:
            history_s = self.history_s
            history_AF = self.history_AF
            history_ceq_norm = self.history_ceq_norm
            hist_ceq_avg_norm = self.hist_ceq_avg_norm
            title_suffix = ""
        
        if not history_s:
            print(f"Warning: No history data to plot for {filename}")
            return
        
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

        ax1.plot(history_s, history_AF, 'b-', linewidth=1.5)
        ax1.set_ylabel('Action Functional')
        ax1.set_title(f'Integration History{title_suffix}')
        ax1.grid(True)

        ax2.semilogy(history_s, history_ceq_norm, 'r-', linewidth=1.5)
        ax2.set_ylabel('||ceq||_max')
        ax2.grid(True)

        ax3.semilogy(history_s, hist_ceq_avg_norm, 'g-', linewidth=1.5)
        ax3.set_xlabel('s')
        ax3.set_ylabel('||ceq||_avg')
        ax3.grid(True)
        
        plt.tight_layout()
        plt.savefig(filename, dpi=150)
        plt.close(fig)
        print(f"Saved plot to {filename}")


    def plot_both_phases(self, filename_base):
        """
        Plot Phase 1 and Phase 2 history side by side.
        
        Args:
            filename_base: Base filename (will append _ph1_ph2_comparison.png)
        """
        has_ph1 = len(self.history_s_ph1) > 0
        has_ph2 = len(self.history_s_ph2) > 0
        
        if not has_ph1 and not has_ph2:
            print(f"Warning: No history data to plot")
            return
        
        fig, axes = plt.subplots(3, 2, figsize=(14, 10))
        
        # Phase 1 (left column)
        if has_ph1:
            axes[0, 0].plot(self.history_s_ph1, self.history_AF_ph1, 'b-', linewidth=1.5)
            axes[0, 0].set_ylabel('Action Functional')
            axes[0, 0].set_title('Phase 1: Action Functional')
            axes[0, 0].grid(True)
            
            axes[1, 0].semilogy(self.history_s_ph1, self.history_ceq_norm_ph1, 'r-', linewidth=1.5)
            axes[1, 0].set_ylabel('||ceq||_max')
            axes[1, 0].set_title('Phase 1: Max Constraint Violation')
            axes[1, 0].grid(True)
            
            axes[2, 0].semilogy(self.history_s_ph1, self.hist_ceq_avg_norm_ph1, 'g-', linewidth=1.5)
            axes[2, 0].set_xlabel('s')
            axes[2, 0].set_ylabel('||ceq||_avg')
            axes[2, 0].set_title('Phase 1: Avg Constraint Violation')
            axes[2, 0].grid(True)
        else:
            for i in range(3):
                axes[i, 0].text(0.5, 0.5, 'Phase 1 Skipped', ha='center', va='center', 
                            transform=axes[i, 0].transAxes, fontsize=14)
                axes[i, 0].set_title(f'Phase 1')
        
        # Phase 2 (right column)
        if has_ph2:
            axes[0, 1].plot(self.history_s_ph2, self.history_AF_ph2, 'b-', linewidth=1.5)
            axes[0, 1].set_ylabel('Action Functional')
            axes[0, 1].set_title('Phase 2: Action Functional')
            axes[0, 1].grid(True)
            
            axes[1, 1].semilogy(self.history_s_ph2, self.history_ceq_norm_ph2, 'r-', linewidth=1.5)
            axes[1, 1].set_ylabel('||ceq||_max')
            axes[1, 1].set_title('Phase 2: Max Constraint Violation')
            axes[1, 1].grid(True)
            
            axes[2, 1].semilogy(self.history_s_ph2, self.hist_ceq_avg_norm_ph2, 'g-', linewidth=1.5)
            axes[2, 1].set_xlabel('s')
            axes[2, 1].set_ylabel('||ceq||_avg')
            axes[2, 1].set_title('Phase 2: Avg Constraint Violation')
            axes[2, 1].grid(True)
        else:
            for i in range(3):
                axes[i, 1].text(0.5, 0.5, 'Phase 2 Not Run', ha='center', va='center',
                            transform=axes[i, 1].transAxes, fontsize=14)
                axes[i, 1].set_title(f'Phase 2')
        
        plt.tight_layout()
        filename = f"{filename_base}_ph1_ph2_comparison.png"
        plt.savefig(filename, dpi=150)
        plt.close(fig)
        print(f"Saved comparison plot to {filename}")

    def run_ALM_two_phase(self, pset, pset_ph1=None, mode="ALM", use_jacobian=False, 
                      skip_ph1=False, force_ph2=False, return_separate_results=False,phase1_only=False):
        """
            Two-phase Augmented Lagrangian Method solver.
            
            Args:
                pset: Full problem parameter set for Phase 2
                pset_ph1: Phase 1 parameter set (if None, uses copy of pset)
                mode: Mode for Phase 2 ("ALM")
                use_jacobian: Whether to use Jacobian
                skip_ph1: Skip Phase 1 entirely
                force_ph2: Force Phase 2 even if Phase 1 fails
                return_separate_results: Return separate states/multipliers results
            
            Returns:
                result: ResultBase object with two-phase timing and flags
            """
       
        
        # 
        if pset_ph1 is None:
            pset_ph1 = copy.deepcopy(pset)
        #
        #

        self.reset_history()
        self.history_s_ph1 = []
        self.history_AF_ph1 = []
        self.history_ceq_norm_ph1 = []
        self.hist_ceq_avg_norm_ph1 = []
        self.history_s_ph2 = []
        self.history_AF_ph2 = []
        self.history_ceq_norm_ph2 = []
        self.hist_ceq_avg_norm_ph2 = []
        flag_boxes_ph1 = None
        flag_input_ph1 = None
        flag_obs_ph1 = None
        flag_state_ph1 = None
        action_functional_start_ph1 = None
        penalty_start_ph1 = None
        action_functional_with_penalty_start_ph1 = None
        action_functional_end_ph1 = None
        penalty_end_ph1 = None
        action_functional_with_penalty_end_ph1 = None

        max_g_ph1_ini = None
        max_g_ph1_fin = None
        max_g_ph2_ini = None
        max_g_ph2_fin = None

        norm_dps_values_ds_ini = None
        norm_dps_values_ds_fin = None
        # detailed_ph1 = []
        # detailed_ph2 = []
        interior_nodes = pset.p -1
        n_states = 2 * pset.N
        dt = 1e-2
        n_states_flat = interior_nodes * n_states 
        DUMMY_TIMEOUT_PH1 = 0.0
        if (pset_ph1.p != pset.p) or (pset_ph1.N != pset.N) or \
            (not np.array_equal(pset_ph1.X0, pset.X0)) or (not np.array_equal(pset_ph1.Xf, pset.Xf)):
            raise ValueError("pset_ph1 and pset are not consistent (difference in p or N or X0 or Xf)")
        transformer = Cheb(pset.p, pset.N, pset.X0, pset.Xf)
        # Get dimensions
        # In your test, after creating pset:
        print(f"Constraint list: {pset.constraint_list}")
        dims = pset.get_dimensions()
        print(f"Dimensions: {dims}")
        print(f"n_DFC: {pset.n_DFC}")
        
        # =================== INITIAL FEASIBILITY CHECK ===================
        if skip_ph1:
            flag = True
            y0_alm_ph2 = pset.init_ps_values.reshape(-1)
            t_solve_ph1 = 0
            print("Feasibility check on initial guess was skipped.")
        elif phase1_only:
            # Skip feasibility check when only running Phase 1
            flag = False
            print("Running Phase 1 only - skipping feasibility check.")
        else:
            
            initial_states_flat = pset.init_ps_values[:dims['n_states'] * (pset.p-1)]
            initial_states_matrix = initial_states_flat.reshape(dims['n_states'], (pset.p-1))
            X_init = transformer.encode(initial_states_matrix)
            Xd_init = np.dot(pset.D, X_init).astype(dtype=np.double, order='F')
            #
            flag_obs, flag_state, flag_input, flag_boxes = self.check_traj(pset_ph1, X_init, Xd_init)
            flag = flag_obs and flag_state and flag_input and flag_boxes
            
            print(f"Initial guess feasibility check: {flag}")
            #flag = False
            if flag:
                print("Initial guess is feasible. Phase 1 skipped!")
                y0_alm_ph2 = pset.init_ps_values.reshape(-1)
                t_solve_ph1 = 0
        #------------------------------------------PHASE 1----------------------------------
        if not flag or phase1_only:
            print("Initial guess not feasible. Starting Phase 1...")
            try:
                self.is_phase1 = "phase1"
                aghf_alm_ph1 = Aghf(pset=pset_ph1, mode="ALM_phase1", use_jacobian=use_jacobian,
                               scaling=getattr(pset_ph1, "time_scaling_factor", 1.0))
                print("Phase 1 ALM solver initialized")
                
                self.curr_aghf = aghf_alm_ph1
                # Phase 1 initial conditions
                y0_alm_ph1 = pset_ph1.init_ps_values.reshape(-1)
                print(f"Phase 1 initial conditions shape: {y0_alm_ph1.shape}")
                
                # expected_dim = dims['total_dim'] * (pset.p-1)
                # if y0_alm_ph1.shape[0] != expected_dim:
                #     raise ValueError(f"Phase 1 initial conditions dimension {y0_alm_ph1.shape[0]} "
                #                 f"doesn't match expected {expected_dim}")
                #
                t_ini_ph1 = time.time()
                self.curr_pset = pset_ph1
                
                
                res_ph1 = odeint(rhsfun=aghf_alm_ph1.rhs_pde_scikits_timescaling_ALM,
                           tout=pset_ph1.s_span,
                           y0=y0_alm_ph1,
                           method=pset_ph1.method_name, 
                           max_steps=pset_ph1.max_steps,
                           atol=pset_ph1.abs_tol, 
                           rtol=pset_ph1.rel_tol, 
                           old_api=False, **self.roots)
                #
                t_solve_ph1 = time.time() - t_ini_ph1
                sol_ph1 = res_ph1.values.y
                
                # self.save_phase1_history()
                #y0_alm_ph2 = sol_ph1[-1]
                s_values = res_ph1.values.t
                # 
                # best_idx = np.clip(int(np.round(self.curr_min_s)), 0, len(sol_ph1) - 1)
                # sol_ph1 = sol_ph1[:best_idx, :]
                # s_values= s_values[:best_idx]
                #sol_ph1 = self._strip_interpolation_multipliers(sol_ph1, pset_ph1)
                print(f"Phase 1 integration completed in {t_solve_ph1:.2f} seconds")
                # print(f"=== Phase 1 State Tracking ===")
                # print(f"curr_min_s: {self.curr_min_s}, curr_min_AF: {self.curr_min_AF}")
                # print(f"curr_truncate_s: {self.curr_truncate_s}, curr_truncate_AF: {self.curr_truncate_AF}")
                # print(f"sol_ph1 final s: {s_values[-1]}")
                # print(f"sol_ph1[-1] same as curr_min_ps_values? {np.allclose(sol_ph1[-1], self.curr_min_ps_values) if self.curr_min_ps_values is not None else 'N/A'}")
                # print(f"sol_ph1[-1] same as curr_truncate_ps_values? {np.allclose(sol_ph1[-1], self.curr_truncate_ps_values) if self.curr_truncate_ps_values is not None else 'N/A'}")
                # # Check if curr_min_ps_values exists anywhere in sol
                # found = False
                # for i, row in enumerate(sol_ph1):
                #     if np.allclose(row, self.curr_min_ps_values):
                #         print(f"Found at index {i}, s = {s_values[i]}")
                #         found = True
                #         break

                # if not found:
                #     print("curr_min_ps_values is NOT in sol")
                    
                #     # How close is the closest one?
                #     distances = [np.linalg.norm(row - self.curr_min_ps_values) for row in sol_ph1]
                #     closest_idx = np.argmin(distances)
                #     print(f"Closest is index {closest_idx}, s = {s_values[closest_idx]}, distance = {distances[closest_idx]}")
                #ipdb.set_trace()
                filename = 'phase1_hist_ceqandAF'
                
                # self.plot_ceq_and_af(filename)
                
                ##-----act func comp
                ps_values_states_ph1 = sol_ph1[:,:n_states_flat]
                ps_values_mu_ph1 = sol_ph1[:, n_states_flat:]
                  
                ps_values_states_start = ps_values_states_ph1[0, :]
                ps_values_mu_start = ps_values_mu_ph1[0, :]
                detailed_metrics_interp_ph1 = {
                    'ini': {}, 'fin': {}
                }
                num_steps = int((2 / dt) + 1)
                t = np.linspace(aghf_alm_ph1.cheb_t[0], aghf_alm_ph1.cheb_t[-1], num_steps)
                    #The interpolation stuff
                
                if aghf_alm_ph1.n_interpolation != 0:
                    

                    X_spec_t, Xd_spec_t = aghf_alm_ph1.get_X_Xd_spec_t(ps_values_states_start, t)
                    n_interpolation = aghf_alm_ph1.n_interpolation
                    
                    t_interpolation = np.array([
                    (2.0 * (ii + 1) - n_interpolation - 1.0) / (n_interpolation + 1.0)
                    for ii in range(n_interpolation)
                    ])
                    interp_indices = np.array([np.argmin(np.abs(t - val)) for val in t_interpolation])
                    X_all = []
                    Xd_all = []

                    for i in interp_indices:
                        X_interp = X_spec_t[i]
                        Xd_interp = Xd_spec_t[i]
                        X_all.append(X_interp)
                        Xd_all.append(Xd_interp)

                    X_matrix = np.vstack(X_all)  # Shape: (5, 14)
                    Xd_matrix = np.vstack(Xd_all)  # Shape: (5, 14)
                    X_matrix = np.asfortranarray(X_matrix[1:-1, :])
                    Xd_matrix = np.asfortranarray(Xd_matrix[1:-1, :])

                    
                    
                    detailed_metrics_interp_ph1['ini'] = self.get_detailed_constraint_analysis(pset, X_matrix, Xd_matrix)



                #g_obs_interp, g_state_interp, g_input_interp, g_boxes_interp = self.get_constraint_violations(pset, X_matrix, Xd_matrix)
                # End of interpolation stuff

                
                action_functional_start_ph1, penalty_start_ph1, action_functional_with_penalty_start_ph1 = aghf_alm_ph1.get_action_functional_with_ALM(
                    ps_values_states_start, ps_values_mu_start, dt, "phase1"
                )
                
                ps_values_states_end = ps_values_states_ph1[-1, :]  # or [num_trajectories_ph1-1, :]
                ps_values_mu_end = ps_values_mu_ph1[-1, :]
                #Interpolation stuff----
                if aghf_alm_ph1.n_interpolation != 0:
                    X_spec_t, Xd_spec_t = aghf_alm_ph1.get_X_Xd_spec_t(ps_values_states_end, t)


                    X_all = []
                    Xd_all = []

                    for i in interp_indices:
                        X_interp = X_spec_t[i]
                        Xd_interp = Xd_spec_t[i]
                        X_all.append(X_interp)
                        Xd_all.append(Xd_interp)

                    X_matrix = np.vstack(X_all)  # Shape: (5, 14)
                    Xd_matrix = np.vstack(Xd_all)  # Shape: (5, 14)
                    X_matrix = np.asfortranarray(X_matrix[1:-1, :])
                    Xd_matrix = np.asfortranarray(Xd_matrix[1:-1, :])
                    

                    detailed_metrics_interp_ph1['fin'] = self.get_detailed_constraint_analysis(pset, X_matrix, Xd_matrix)
                #Interp ends
                

                action_functional_end_ph1, penalty_end_ph1, action_functional_with_penalty_end_ph1 = aghf_alm_ph1.get_action_functional_with_ALM(
                    ps_values_states_end, ps_values_mu_end, dt , "phase1"
                )

                # Compute for initial trajectory (index 0)
                ps_values_states_only_ini = ps_values_states_ph1[0,:]
                ps_values_mu_only_ini = ps_values_mu_ph1[0,:]

                Xi_e_ini, dXi_e_ini, ddXi_e_ini, X0_dX0_ddX0_ini, Xf_dXf_ddXf_ini = aghf_alm_ph1.get_Xi_dXi_ddXi_evol(ps_values_states_only_ini)
                mu_e_ini, dmu_e_ini, ddmu_e_ini, mu0_dmu0_ddmu0_ini, muf_dmuf_ddmuf_ini = aghf_alm_ph1.get_mu_dmu_ddmu_evol(ps_values_mu_only_ini.reshape(-1,1))

                d_ps_values_ds_ini = aghf_alm_ph1.compute_d_ps_values_ds(Xi_e_ini, mu_e_ini, dXi_e_ini, ddXi_e_ini, X0_dX0_ddX0_ini, Xf_dXf_ddXf_ini)
                norm_dps_values_ds_ini = np.linalg.norm(d_ps_values_ds_ini, ord=np.inf)

                # Compute for final trajectory (index -1)
                ps_values_end = self.curr_min_ps_values
                #ps_values_end = sol_ph1[-1]
                ps_values_states_only_fin = ps_values_end[:n_states_flat]
                ps_values_mu_only_fin = ps_values_end[n_states_flat:]


                # ps_values_states_only_fin = ps_values_states_ph1[-1,:]
                # ps_values_mu_only_fin = ps_values_mu_ph1[-1,:]

                Xi_e_fin, dXi_e_fin, ddXi_e_fin, X0_dX0_ddX0_fin, Xf_dXf_ddXf_fin = aghf_alm_ph1.get_Xi_dXi_ddXi_evol(ps_values_states_only_fin)
                mu_e_fin, dmu_e_fin, ddmu_e_fin, mu0_dmu0_ddmu0_fin, muf_dmuf_ddmuf_fin = aghf_alm_ph1.get_mu_dmu_ddmu_evol(ps_values_mu_only_fin.reshape(-1,1))

                d_ps_values_ds_fin = aghf_alm_ph1.compute_d_ps_values_ds(Xi_e_fin, mu_e_fin, dXi_e_fin, ddXi_e_fin, X0_dX0_ddX0_fin, Xf_dXf_ddXf_fin)
                norm_dps_values_ds_fin = np.linalg.norm(d_ps_values_ds_fin, ord=np.inf)
                detailed_ph1 = self.compute_detailed_constraint_evolution(
                    sol_ph1, s_values, dims, pset_ph1, transformer, "PHASE 1"
                )
                
                
                max_g_evolution = {
                'state_limits': [],
                'input_limits': [], 
                'box_obstacles': [],
                'sph_obstacles':[],
                'overall': []
                }
                
                sample_indices = np.arange(0, len(s_values), 1)
                if sample_indices[-1] != len(s_values) - 1:
                    sample_indices = np.append(sample_indices, len(s_values) - 1)
                #
                for  idx,i in enumerate(sample_indices):
                    current_solution = sol_ph1[i].reshape(-1, 1)
                    current_states = current_solution[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
                    # Transform to physical coordinates
                    X_curr = transformer.encode(current_states)
                    
                    
                    

                    Xd_curr = np.dot(pset.D, X_curr).astype(dtype=np.double, order='F')
                    
                    
                    g_obs, g_state, g_input, g_boxes = self.get_constraint_violations(pset, X_curr, Xd_curr)

                    #
                    # Store maximum violations
                    # State limits
                    # State limits
                    if g_state.size > 0:
                        max_g_evolution['state_limits'].append(np.max(g_state))
                    else:
                        max_g_evolution['state_limits'].append(0)

                    # Input limits
                    if g_input.size > 0:
                        max_g_evolution['input_limits'].append(np.max(g_input))
                    else:
                        max_g_evolution['input_limits'].append(0)

                    # Box obstacles
                    if g_boxes.size > 0:
                        max_g_evolution['box_obstacles'].append(np.max(g_boxes))
                    else:
                        max_g_evolution['box_obstacles'].append(0)

                    # Spherical obstacles
                    if g_obs.size > 0:
                        max_g_evolution['sph_obstacles'].append(np.max(g_obs))
                    else:
                        max_g_evolution['sph_obstacles'].append(0)
                    all_violations = []
                    
                    if g_state.size > 0: all_violations.extend(g_state)
                    if g_input.size > 0: all_violations.extend(g_input)
                    if g_boxes.size > 0: all_violations.extend(g_boxes)
                    if g_obs.size > 0: all_violations.extend(g_obs)
                    
                    
                    max_g_evolution['overall'].append(np.max(all_violations) if len(all_violations) > 0 else 0)
                    
                    #
                #
                max_g_ph1_ini = max_g_evolution['overall'][0]
                max_g_ph1_fin = max_g_evolution['overall'][-1]
                #
                if phase1_only:
                    print("Phase 1 only mode - returning Phase 1 results")
                    result_ph1 = ResultBase(
                        sol=sol_ph1,
                        t_solve_ph1=t_solve_ph1,
                        t_solve_ph2=0.0,
                        timeout=self.timeout,
                        type_result=ResultType.SUCCESS,
                        pset=pset,
                        pset_ph1=pset_ph1,
                        post_ph2_flag_obs=False,  # Set to False since we're not running Phase 2
                        post_ph2_flag_state=False,
                        post_ph2_flag_input=False,
                        post_ph2_flag_boxes=False
                        )
                    if return_separate_results:
                        if len(sol_ph1) > 0:
                            states_sol = sol_ph1[:, :dims['n_states'] * (pset.p-1)]
                            multipliers_sol = sol_ph1[:, dims['n_states'] * (pset.p-1):]
                            result_states = ResultBase(
                                sol=states_sol, t_solve_ph1=t_solve_ph1, t_solve_ph2=0.0,
                                timeout=self.timeout, type_result=ResultType.SUCCESS, pset=pset, pset_ph1=pset_ph1,
                                post_ph2_flag_obs=False, post_ph2_flag_state=False,
                                post_ph2_flag_input=False, post_ph2_flag_boxes=False
                                )
                            result_multipliers = ResultBase(
                                sol=multipliers_sol, t_solve_ph1=t_solve_ph1, t_solve_ph2=0.0,
                                timeout=self.timeout, type_result=ResultType.SUCCESS, pset=pset, pset_ph1=pset_ph1,
                                post_ph2_flag_obs=False, post_ph2_flag_state=False,
                                post_ph2_flag_input=False, post_ph2_flag_boxes=False
                                )
                            return result_states, result_multipliers
                    else:
                        return result_ph1, result_ph1
                    return result_ph1


                # Extract final Phase 1 solution and check feasibility
                final_solution_ph1 = sol_ph1[-1].reshape(-1, 1)
                final_states_ph1 = final_solution_ph1[:dims['n_states'] * (pset.p-1)]
                final_states_matrix = final_states_ph1.reshape(dims['n_states'], (pset.p-1))
                # Transform to physical coordinates
                X_post_phase1 = transformer.encode(final_states_matrix)
                Xd_post_phase1 = np.dot(pset.D, X_post_phase1).astype(dtype=np.double, order='F')
                #
                # Use your existing check_traj function - same as run_single!
                flag_obs_ph1, flag_state_ph1, flag_input_ph1, flag_boxes_ph1 = \
                    self.check_traj(pset_ph1, X_post_phase1, Xd_post_phase1)
                
                flag_post_phase1 = flag_obs_ph1 and flag_state_ph1 and flag_input_ph1 and flag_boxes_ph1
                
                print("#"*50)
                print("flag_post_phase1: ", flag_post_phase1)
                if flag_post_phase1:
                    print("Phase 1 Success!")
                    y0_alm_ph2 = sol_ph1[-1]  # Use Phase 1 solution as Phase 2 initial guess
                    #y0_alm_ph2 = self.curr_min_ps_values.copy()
                elif force_ph2:
                    print("Phase 1 Failed but forcing Phase 2!")
                    #y0_alm_ph2 = self.curr_min_ps_values.copy()
                    y0_alm_ph2 = sol_ph1[-1]
                else:
                    print("Phase 1 failed!")
                    result = ResultBase(sol=[], t_solve_ph1=t_solve_ph1, t_solve_ph2=0.0,
                                  timeout=DUMMY_TIMEOUT_PH1, type_result=ResultType.CVODE_ERROR,
                                  pset=pset, pset_ph1=pset_ph1)
                    if return_separate_results:
                        return result, result
                    return result

            except Exception as e:
                print(f"Phase 1 ALM integration failed: {e}")
                result = ResultBase(sol=[], t_solve_ph1=DUMMY_TIMEOUT_PH1, t_solve_ph2=0.0,
                              timeout=DUMMY_TIMEOUT_PH1, type_result=ResultType.CVODE_ERROR,
                              pset=pset, pset_ph1=pset_ph1)
                if return_separate_results:
                    return result, result
                return result
        
        print("Starting Phase 2 with full ALM...")
        try:
            #
            self.prev_AF = np.inf
            
            
            self.curr_truncate_s = 0
            self.curr_truncate_ps_values = None
            self.curr_truncate_AF = np.inf
            self.curr_min_s = 0
            self.curr_min_ps_values = None
            self.curr_min_AF = np.inf
            self.is_phase1 = "phase2"
            self.curr_pset = pset
            self.history_s = []
            self.history_AF = []
            self.history_ceq_norm = []
            self.hist_ceq_avg_norm = []
            aghf_alm_ph2 = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian,
                           scaling=getattr(pset, "time_scaling_factor", 1.0))
            aghf_alm_ph1 = aghf_alm_ph2
            print("Phase 2 ALM solver initialized")
            print(f"Phase 2 initial conditions shape: {y0_alm_ph2.shape}")
            
            num_steps = int((2 / dt) + 1)
            expected_dim = dims['total_dim'] * (pset.p-1)
            # if y0_alm_ph2.shape[0] != expected_dim:
            #     raise ValueError(f"Phase 2 initial conditions dimension {y0_alm_ph2.shape[0]} "
            #                 f"doesn't match expected {expected_dim}")
            t_ini_ph2 = time.time()
            self.curr_aghf = aghf_alm_ph2
            
            
            res_ph2 = odeint(rhsfun=aghf_alm_ph2.rhs_pde_scikits_timescaling_ALM,
                            tout=pset.s_span,
                            y0=y0_alm_ph2,
                            method=pset.method_name, max_steps=pset.max_steps,
                            atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False,**self.roots)
            
            t_solve_ph2 = time.time() - t_ini_ph2
            #self.save_phase2_history()
            sol = res_ph2.values.y
            s_values = res_ph2.values.t
            sol = self._strip_interpolation_multipliers(sol, pset)
            best_idx = np.clip(int(np.round(self.curr_min_s)), 0, len(sol) - 1)
            # if best_idx == 0:
            #     sol = sol[:1, :]
            #     s_values = s_values[:1]
            #     print("Edge case: taking first trajectory since best_idx = 0")
            # else:

            #     sol = sol[:best_idx, :]
            #     s_values= s_values[:best_idx]
            type_result = ResultType.SUCCESS
            ps_values_states_ph2 = sol[:,:n_states_flat]
            ps_values_mu_ph2 = sol[:, n_states_flat:]
            #ipdb.set_trace()
            filename = 'phase2_hist_ceqandAF'
            #self.plot_ceq_and_af(filename)
            detailed_metrics_interp_ph2 = {
                    'ini': {}, 'fin': {}
                }
            
            num_points = int((2 / dt) + 1)
            t = np.linspace(-1, 1, num_points)
            t_interp = np.linspace(aghf_alm_ph1.cheb_t[0], aghf_alm_ph1.cheb_t[-1], num_steps)
            # Compute for initial trajectory (index 0)
            ps_values_states_only_ini = ps_values_states_ph2[0,:]
            ps_values_mu_only_ini = ps_values_mu_ph2[0,:]
            if aghf_alm_ph1.n_interpolation != 0:
                #Interpolation
                X_spec_t, Xd_spec_t = aghf_alm_ph1.get_X_Xd_spec_t(ps_values_states_only_ini, t_interp)
                X_all = []
                Xd_all = []
                for i in interp_indices:
                    X_interp = X_spec_t[i]
                    Xd_interp = Xd_spec_t[i]
                    X_all.append(X_interp)
                    Xd_all.append(Xd_interp)
                X_matrix = np.vstack(X_all)  # Shape: (5, 14)
                Xd_matrix = np.vstack(Xd_all)  # Shape: (5, 14)
                X_matrix = np.asfortranarray(X_matrix[1:-1, :])
                Xd_matrix = np.asfortranarray(Xd_matrix[1:-1, :])
                detailed_metrics_interp_ph2['ini'] = self.get_detailed_constraint_analysis(pset, X_matrix, Xd_matrix)
                #End of Interpolation



            Xi_e_ini, dXi_e_ini, ddXi_e_ini, X0_dX0_ddX0_ini, Xf_dXf_ddXf_ini = aghf_alm_ph2.get_Xi_dXi_ddXi_evol(ps_values_states_only_ini)
            mu_e_ini, dmu_e_ini, ddmu_e_ini, mu0_dmu0_ddmu0_ini, muf_dmuf_ddmuf_ini = aghf_alm_ph2.get_mu_dmu_ddmu_evol(ps_values_mu_only_ini.reshape(-1,1))
            

            # Add u_sq computation for initial trajectory
            q_ini, qd_ini, qdd_ini = aghf_alm_ph2.get_q_qd_qdd(ps_values_states_only_ini, t)
            u_sq_U_mat_ini = self.compute_u_sq(q_ini, qd_ini, qdd_ini, dt)
            u_sq_ini = u_sq_U_mat_ini[0]
            print("Norm U ini:",u_sq_ini)

            # Compute for final trajectory (index -1)

            ps_values_states_only_fin = ps_values_states_ph2[-1,:]
            ps_values_mu_only_fin = ps_values_mu_ph2[-1,:]

            Xi_e_fin, dXi_e_fin, ddXi_e_fin, X0_dX0_ddX0_fin, Xf_dXf_ddXf_fin = aghf_alm_ph2.get_Xi_dXi_ddXi_evol(ps_values_states_only_fin)
            mu_e_fin, dmu_e_fin, ddmu_e_fin, mu0_dmu0_ddmu0_fin, muf_dmuf_ddmuf_fin = aghf_alm_ph2.get_mu_dmu_ddmu_evol(ps_values_mu_only_fin.reshape(-1,1))
            #Interpolation
            
            if aghf_alm_ph1.n_interpolation != 0:
                X_spec_t, Xd_spec_t = aghf_alm_ph1.get_X_Xd_spec_t(ps_values_states_only_fin, t_interp)

                X_all = []
                Xd_all = []
                for i in interp_indices:
                    X_interp = X_spec_t[i]
                    Xd_interp = Xd_spec_t[i]
                    X_all.append(X_interp)
                    Xd_all.append(Xd_interp)
                X_matrix = np.vstack(X_all)  # Shape: (5, 14)
                Xd_matrix = np.vstack(Xd_all)  # Shape: (5, 14)
                X_matrix = np.asfortranarray(X_matrix[1:-1, :])
                Xd_matrix = np.asfortranarray(Xd_matrix[1:-1, :])
                detailed_metrics_interp_ph2['fin'] = self.get_detailed_constraint_analysis(pset, X_matrix, Xd_matrix)
            #interpolation ends


            
            # Add u_sq computation for final trajectory
            q_fin, qd_fin, qdd_fin = aghf_alm_ph2.get_q_qd_qdd(ps_values_states_only_fin, t)
            u_sq_U_mat_fin = self.compute_u_sq(q_fin, qd_fin, qdd_fin, dt)
            u_sq_fin = u_sq_U_mat_fin[0]
            print("Norm U fin:",u_sq_fin)
            
            ##
            #
            print(f"Phase 2 integration completed in {t_solve_ph2:.2f} seconds")
            print(f"Total solve time: {t_solve_ph1 + t_solve_ph2:.2f} seconds")
            
            
            detailed_ph2 = self.compute_detailed_constraint_evolution(
                sol, s_values, dims, pset, transformer, "PHASE 2"
            )
            
            sample_indices = np.arange(0, len(s_values), 1)
            max_g_evolution_ph2 = {
                'state_limits': [],
                'input_limits': [], 
                'box_obstacles': [],
                'sph_obstacles':[],
                'overall': []
                }
            if sample_indices[-1] != len(s_values) - 1:
                sample_indices = np.append(sample_indices, len(s_values) - 1)
            #
            for  idx,i in enumerate(sample_indices):
                current_solution = sol[i].reshape(-1, 1)
                current_states = current_solution[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
                # Transform to physical coordinates
                X_curr = transformer.encode(current_states)
                Xd_curr = np.dot(pset.D, X_curr).astype(dtype=np.double, order='F')
                g_obs, g_state, g_input, g_boxes = self.get_constraint_violations(pset, X_curr, Xd_curr)
                # Store maximum violations
                # max_g_evolution_ph2['state_limits'].append(np.max(g_state) if len(g_state) > 0 else 0)
                # max_g_evolution_ph2['input_limits'].append(np.max(g_input) if len(g_input) > 0 else 0)
                # max_g_evolution_ph2['box_obstacles'].append(np.max(g_boxes) if len(g_boxes) > 0 else 0)
                # max_g_evolution['sph_obstacles'].append(np.max(g_obs) if len(g_obs) > 0 else 0)

                # all_violations = []
                # if len(g_state) > 0: all_violations.extend(g_state)
                # if len(g_input) > 0: all_violations.extend(g_input)
                # if len(g_boxes) > 0: all_violations.extend(g_boxes)
                # if len(g_obs) > 0: all_violations.extend(g_obs)
                # State limits
                if g_state.size > 0:
                    max_g_evolution_ph2['state_limits'].append(np.max(g_state))
                else:
                    max_g_evolution_ph2['state_limits'].append(0)

                # Input limits
                if g_input.size > 0:
                    max_g_evolution_ph2['input_limits'].append(np.max(g_input))
                else:
                    max_g_evolution_ph2['input_limits'].append(0)

                # Box obstacles
                if g_boxes.size > 0:
                    max_g_evolution_ph2['box_obstacles'].append(np.max(g_boxes))
                else:
                    max_g_evolution_ph2['box_obstacles'].append(0)

                # Spherical obstacles
                if g_obs.size > 0:
                    max_g_evolution_ph2['sph_obstacles'].append(np.max(g_obs))
                else:
                    max_g_evolution_ph2['sph_obstacles'].append(0)
                
                all_violations = []
                if g_state.size > 0: all_violations.extend(g_state)
                if g_input.size > 0: all_violations.extend(g_input)
                if g_boxes.size > 0: all_violations.extend(g_boxes)
                if g_obs.size > 0: all_violations.extend(g_obs)
                
                max_g_evolution_ph2['overall'].append(np.max(all_violations) if len(all_violations) > 0 else 0)
            
            
            max_g_ph2_ini = max_g_evolution_ph2['overall'][0]
            max_g_ph2_fin = max_g_evolution_ph2['overall'][-1]
            # Final solution analysis using your existing check_traj
            final_solution = sol[-1].reshape(-1, 1)
            final_states = final_solution[:dims['n_states'] * (pset.p-1)].reshape(dims['n_states'], (pset.p-1))
            X_fin = transformer.encode(final_states)
            Xd_fin = np.dot(pset.D, X_fin).astype(dtype=np.double, order='F')
            #
            post_ph2_flag_obs, post_ph2_flag_state, post_ph2_flag_input, post_ph2_flag_boxes = \
            self.check_traj(pset, X_fin, Xd_fin,True)
            # Extract final multipliers
            final_matrix = final_solution.reshape(dims['total_dim'], pset.p - 1)
            # states_fin, mu_fin = pset.extract_states_and_multipliers(final_matrix)
            # print(f"Final multiplier range: [{np.min(mu_fin):.3e}, {np.max(mu_fin):.3e}]")
        except Exception as err:
            print(f"Phase 2 ALM integration failed: {err}")
            
            sol = []
            t_solve_ph2 = self.timeout
            type_result = ResultType.CVODE_ERROR
            post_ph2_flag_obs = False
            post_ph2_flag_state = False
            post_ph2_flag_input = False
            post_ph2_flag_boxes = False
        
        # Safely nuke PH1 if missing or empty
        # if 'detailed_metrics_interp_ph1' not in locals():
        #     detailed_metrics_interp_ph1 = None
        # else:
        #     if detailed_metrics_interp_ph1 == {"ini": {}, "fin": {}}:
        #         detailed_metrics_interp_ph1 = None

        # # Safely nuke PH2 if missing or empty
        # if 'detailed_metrics_interp_ph2' not in locals():
        #     detailed_metrics_interp_ph2 = None
        # else:
        #     if detailed_metrics_interp_ph2 == {"ini": {}, "fin": {}}:
        #         detailed_metrics_interp_ph2 = None


        
        result_full = ResultBase(
        sol=sol,
        t_solve_ph1=t_solve_ph1,
        t_solve_ph2=t_solve_ph2,
        timeout=self.timeout,
        type_result=type_result,
        pset=pset,
        pset_ph1=pset_ph1,
        post_ph2_flag_obs=post_ph2_flag_obs,
        post_ph2_flag_state=post_ph2_flag_state,
        post_ph2_flag_input=post_ph2_flag_input,
        post_ph2_flag_boxes=post_ph2_flag_boxes,
        # Existing action functional values
        action_functional_start_ph1=action_functional_start_ph1,
        penalty_start_ph1=penalty_start_ph1,
        action_functional_with_penalty_start_ph1=action_functional_with_penalty_start_ph1,
        action_functional_end_ph1=action_functional_end_ph1,
        penalty_end_ph1=penalty_end_ph1,
        action_functional_with_penalty_end_ph1=action_functional_with_penalty_end_ph1,
        # Add the new max_g values
        max_g_ph1_ini=max_g_ph1_ini,
        max_g_ph1_fin=max_g_ph1_fin,
        max_g_ph2_ini=max_g_ph2_ini,
        max_g_ph2_fin=max_g_ph2_fin,
        norm_dps_values_ds_ini=norm_dps_values_ds_ini,
        norm_dps_values_ds_fin=norm_dps_values_ds_fin,
        flag_obs_ph1=flag_obs_ph1,
        flag_state_ph1=flag_state_ph1,
        flag_input_ph1=flag_input_ph1, 
        flag_boxes_ph1=flag_boxes_ph1,

        # Phase 1 metrics
        max_g_box_ph1_ini=detailed_ph1.get('ini', {}).get('max_g_box') if 'detailed_ph1' in locals() else None,
        num_g_box_ph1_ini=detailed_ph1.get('ini', {}).get('num_g_box') if 'detailed_ph1' in locals() else None,
        average_box_vio_ph1_ini=detailed_ph1.get('ini', {}).get('average_box_vio') if 'detailed_ph1' in locals() else None,
        max_percentage_state_ph1_ini=detailed_ph1.get('ini', {}).get('max_percentage_state') if 'detailed_ph1' in locals() else None,
        num_percentage_state_ph1_ini=detailed_ph1.get('ini', {}).get('num_percentage_state') if 'detailed_ph1' in locals() else None,
        
        max_g_box_ph1_fin=detailed_ph1.get('fin', {}).get('max_g_box') if 'detailed_ph1' in locals() else None,
        num_g_box_ph1_fin=detailed_ph1.get('fin', {}).get('num_g_box') if 'detailed_ph1' in locals() else None,
        average_box_vio_ph1_fin=detailed_ph1.get('fin', {}).get('average_box_vio') if 'detailed_ph1' in locals() else None,
        max_percentage_state_ph1_fin=detailed_ph1.get('fin', {}).get('max_percentage_state') if 'detailed_ph1' in locals() else None,
        num_percentage_state_ph1_fin=detailed_ph1.get('fin', {}).get('num_percentage_state') if 'detailed_ph1' in locals() else None,
        
        # Phase 2 metrics
        max_g_box_ph2_ini=detailed_ph2.get('ini', {}).get('max_g_box') if 'detailed_ph2' in locals() else None,
        num_g_box_ph2_ini=detailed_ph2.get('ini', {}).get('num_g_box') if 'detailed_ph2' in locals() else None,
        average_box_vio_ph2_ini=detailed_ph2.get('ini', {}).get('average_box_vio') if 'detailed_ph2' in locals() else None,
        max_percentage_state_ph2_ini=detailed_ph2.get('ini', {}).get('max_percentage_state') if 'detailed_ph2' in locals() else None,
        num_percentage_state_ph2_ini=detailed_ph2.get('ini', {}).get('num_percentage_state') if 'detailed_ph2' in locals() else None,
        
        max_g_box_ph2_fin=detailed_ph2.get('fin', {}).get('max_g_box') if 'detailed_ph2' in locals() else None,
        num_g_box_ph2_fin=detailed_ph2.get('fin', {}).get('num_g_box') if 'detailed_ph2' in locals() else None,
        average_box_vio_ph2_fin=detailed_ph2.get('fin', {}).get('average_box_vio') if 'detailed_ph2' in locals() else None,
        max_percentage_state_ph2_fin=detailed_ph2.get('fin', {}).get('max_percentage_state') if 'detailed_ph2' in locals() else None,
        num_percentage_state_ph2_fin=detailed_ph2.get('fin', {}).get('num_percentage_state') if 'detailed_ph2' in locals() else None,

        # Phase 1 interpolation metrics
        max_g_box_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('max_g_box') if 'detailed_metrics_interp_ph1' in locals() else None,
        num_g_box_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('num_g_box') if 'detailed_metrics_interp_ph1' in locals() else None,
        average_box_vio_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('average_box_vio') if 'detailed_metrics_interp_ph1' in locals() else None,
        max_percentage_state_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('max_percentage_state') if 'detailed_metrics_interp_ph1' in locals() else None,
        num_percentage_state_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('num_percentage_state') if 'detailed_metrics_interp_ph1' in locals() else None,
        
        max_g_box_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('max_g_box') if 'detailed_metrics_interp_ph1' in locals() else None,
        num_g_box_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('num_g_box') if 'detailed_metrics_interp_ph1' in locals() else None,
        average_box_vio_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('average_box_vio') if 'detailed_metrics_interp_ph1' in locals() else None,
        max_percentage_state_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('max_percentage_state') if 'detailed_metrics_interp_ph1' in locals() else None,
        num_percentage_state_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('num_percentage_state') if 'detailed_metrics_interp_ph1' in locals() else None,

        # Phase 2 interpolation metrics
        max_g_box_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('max_g_box') if 'detailed_metrics_interp_ph2' in locals() else None,
        num_g_box_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('num_g_box') if 'detailed_metrics_interp_ph2' in locals() else None,
        average_box_vio_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('average_box_vio') if 'detailed_metrics_interp_ph2' in locals() else None,
        max_percentage_state_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('max_percentage_state') if 'detailed_metrics_interp_ph2' in locals() else None,
        num_percentage_state_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('num_percentage_state') if 'detailed_metrics_interp_ph2' in locals() else None,
        
        max_g_box_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('max_g_box') if 'detailed_metrics_interp_ph2' in locals() else None,
        num_g_box_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('num_g_box') if 'detailed_metrics_interp_ph2' in locals() else None,
        average_box_vio_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('average_box_vio') if 'detailed_metrics_interp_ph2' in locals() else None,
        max_percentage_state_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('max_percentage_state') if 'detailed_metrics_interp_ph2' in locals() else None,
        num_percentage_state_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('num_percentage_state') if 'detailed_metrics_interp_ph2' in locals() else None,

        # Phase 1 obs interpolation metrics
        max_g_obs_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('max_g_obs') if 'detailed_metrics_interp_ph1' in locals() else None,
        num_g_obs_vio_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('num_g_obs_vio') if 'detailed_metrics_interp_ph1' in locals() else None,
        average_obs_vio_ph1_ini_interp=detailed_metrics_interp_ph1.get('ini', {}).get('average_obs_vio') if 'detailed_metrics_interp_ph1' in locals() else None,
        
        max_g_obs_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('max_g_obs') if 'detailed_metrics_interp_ph1' in locals() else None,
        num_g_obs_vio_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('num_g_obs_vio') if 'detailed_metrics_interp_ph1' in locals() else None,
        average_obs_vio_ph1_fin_interp=detailed_metrics_interp_ph1.get('fin', {}).get('average_obs_vio') if 'detailed_metrics_interp_ph1' in locals() else None,
        
        # Phase 2 obs interpolation metrics
        max_g_obs_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('max_g_obs') if 'detailed_metrics_interp_ph2' in locals() else None,
        num_g_obs_vio_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('num_g_obs_vio') if 'detailed_metrics_interp_ph2' in locals() else None,
        average_obs_vio_ph2_ini_interp=detailed_metrics_interp_ph2.get('ini', {}).get('average_obs_vio') if 'detailed_metrics_interp_ph2' in locals() else None,
        
        max_g_obs_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('max_g_obs') if 'detailed_metrics_interp_ph2' in locals() else None,
        num_g_obs_vio_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('num_g_obs_vio') if 'detailed_metrics_interp_ph2' in locals() else None,
        average_obs_vio_ph2_fin_interp=detailed_metrics_interp_ph2.get('fin', {}).get('average_obs_vio') if 'detailed_metrics_interp_ph2' in locals() else None
)
        
        self.store_experiment(result_full)

        if return_separate_results:
            if len(sol) > 0:
                states_sol = sol[:, :dims['n_states'] * (pset.p-1)]
                multipliers_sol = sol[:, dims['n_states'] * (pset.p-1):]
                
                result_states = ResultBase(
                    sol=states_sol, t_solve_ph1=t_solve_ph1, t_solve_ph2=t_solve_ph2,
                    timeout=self.timeout, type_result=type_result, pset=pset, pset_ph1=pset_ph1,
                    post_ph2_flag_obs=post_ph2_flag_obs, post_ph2_flag_state=post_ph2_flag_state,
                    post_ph2_flag_input=post_ph2_flag_input, post_ph2_flag_boxes=post_ph2_flag_boxes
                )
                result_multipliers = ResultBase(
                sol=multipliers_sol, t_solve_ph1=t_solve_ph1, t_solve_ph2=t_solve_ph2,
                timeout=self.timeout, type_result=type_result, pset=pset, pset_ph1=pset_ph1,
                post_ph2_flag_obs=post_ph2_flag_obs, post_ph2_flag_state=post_ph2_flag_state,
                post_ph2_flag_input=post_ph2_flag_input, post_ph2_flag_boxes=post_ph2_flag_boxes
                )
                
                return result_states, result_multipliers
            else:
                return result_full,result_full
        
        return result_full

    def compute_u_sq(self, q, qd, qdd, dt):
        """
        Args:
            - q (np.ndarray): (len(t), N)
            - qd (np.ndarray): (len(t), N)
            - qdd (np.ndarray): (len(t), N)
            - dt (float): time step to use for the riemman sum
        Returns:
            - u_sq (float): value of the riemmann sum of the norm of the torques squared
        """
        u = self.compute_u_matrix(q, qd, qdd)

        # compute u_sq
        if len(u.shape) == 1:
            u_sq = np.sum(u * u, axis=0) * dt
        else:
            norm_u_real = np.sum(u * u, axis=1)
            # riemman sum to integrate
            u_sq = dt * np.sum(norm_u_real)
        return u_sq, u

    def compute_u_matrix(self, q, qd, qdd, num_threads=1):
        """
        Computes the torques for the given position, velocity, and acceleration profiles.
        Args:
            - q (np.ndarray): (len(t), N)
            - qd (np.ndarray): (len(t), N)
            - qdd (np.ndarray): (len(t), N)
            - num_threads (int): number of threads to use in the computation
        Returns:
            - u (np.ndarray): (len(t), N)
        """
        u = compute_u_matrix_static(q, qd, qdd, self.model, num_threads)
        return u


        
        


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

        # Do phase 1 if required
        if not flag:
            
            aghf_ph1 = Aghf(pset=pset_ph1, mode="phase1", use_jacobian=use_jacobian, 
                            scaling=getattr(pset_ph1, "time_scaling_factor", 1.0))

            # breakpoint()
            try:
                t_ini_ph1 = time.time()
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
                t_solve_ph1 = time.time() - t_ini_ph1              
                sol = res.values.y
                X_post_phase1 = transformer.encode(sol[-1])
                Xd_post_phase1 = np.dot(pset.D, X_post_phase1).astype(dtype=np.double, order='F')
                
                print("#"*50)
                flag_post_phase1 = aghf_ph1.aghf_wrapper.constraints_checker(X_post_phase1, Xd_post_phase1)
                print("flag_post_phase1: ", flag_post_phase1)
                
                # 
                
                
                #  breakpoint()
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
                
                # 
                
                # 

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
        else:
            print("Initial guess is feasible. Phase1 skipped!")
            X_post_phase1 = X_init
            t_solve_ph1 = 0
        
        aghf_ph2 = Aghf(pset=pset, mode=mode, use_jacobian=use_jacobian, scaling=getattr(pset, "time_scaling_factor", 1.0))
        X_post_phase1 = transformer.decode(X_post_phase1).reshape(-1)
        try:
            t_ini_ph2 = time.time()        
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
            t_solve_ph2 = time.time() - t_ini_ph2
            sol = res.values.y
            type_result = ResultType.SUCCESS

            X_fin = transformer.encode(sol[-1])
            Xd_fin = np.dot(pset.D, X_fin).astype(dtype=np.double, order='F')
            post_ph2_flag_obs, post_ph2_flag_state, post_ph2_flag_input, post_ph2_flag_boxes = self.check_traj(pset, X_fin, Xd_fin)
            
            # print("Flag post ph2 post_ph2_flag_boxes: ", post_ph2_flag_boxes)
            
            # 
            
        except Exception as err:
            print("exception: ", err)
            sol = []
            t_solve = self.timeout
            type_result = ResultType.CVODE_ERROR
            post_ph2_flag_obs = False
            post_ph2_flag_state = False
            post_ph2_flag_input = False
        
        print(f"post phase2 time solve: {t_solve_ph1 + t_solve_ph2}")
        
        result = ResultBase(sol=sol, t_solve_ph1=t_solve_ph1, t_solve_ph2=t_solve_ph2, timeout=self.timeout, 
                            type_result=type_result, pset_ph1=pset_ph1, pset=pset,
                            post_ph2_flag_obs=post_ph2_flag_obs, post_ph2_flag_state=post_ph2_flag_state, 
                            post_ph2_flag_input=post_ph2_flag_input, post_ph2_flag_boxes=post_ph2_flag_boxes)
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

    
    def check_traj(self, pset, X_fin, Xd_fin,post_ph2=False,buff = 0.05): 
        print("checking ALM solution") 
    
        # if isinstance(pset, ParameterSetActivatedCompositeALM):
        #     # Create a single wrapper for composite constraint checking
        #     aghf_wrapper = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, 
        #                                                 pset.D, pset.D2, use_jacobian=False)
            
        #     # Set up the same composite constraints as used during optimization
        #     aghf_wrapper.create_composite_ALM_constraints()
            
        #     for constraint in pset.constraint_list:
        #         if constraint["type"] == "input":
        #             aghf_wrapper.add_input_constraints_to_composite(
        #                 constraint["u_lower"], constraint["u_upper"],
        #                 constraint["c_cons"], constraint["k_cons"]
        #             )
        #         elif constraint["type"] == "state":
        #             aghf_wrapper.add_state_constraints_to_composite(
        #                 constraint["x_lower"], constraint["x_upper"], 
        #                 constraint["c_cons"], constraint["k_cons"]
        #             )
        #         elif constraint["type"] == "obstacles":
        #             aghf_wrapper.add_obstacle_constraints_to_composite(
        #                 constraint["obstacles_info"],
        #                 constraint["c_cons"], constraint["k_cons"]
        #             )
        #         elif constraint["type"] == "boxes":
        #             boxes_data = constraint["boxes_data"]
        #             joint_radii = constraint["joint_radii"]
        #             box_centers, box_orientations, box_sizes, joint_radii_cpp = \
        #                 boxes_data.get_box_constraint_format(joint_radii)
                    
        #             aghf_wrapper.add_box_constraints_to_composite(
        #                 box_centers, box_orientations, box_sizes, joint_radii_cpp,
        #                 constraint["c_cons"], constraint["k_cons"]
        #             )
            
        #     # Check all constraints with a single call
           
        #     flag_all = aghf_wrapper.constraints_checker(X_fin, Xd_fin)
            
        #     # For now, return the same flag for all constraint types
        #     # TODO: Could be enhanced to check individual constraint types separately
        #     flag_obs = flag_all
        #     flag_state = flag_all  
        #     flag_input = flag_all
        #     flag_boxes = flag_all
        
        
        print("checking phase2 solution") 
        aghf_wrapper_obscheck = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_statecheck = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_inputcheck = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)
        aghf_wrapper_boxcheck = aghf_pybind.AghfPybindWrapper(pset.fp_urdf, pset.k, pset.j_type, pset.D, pset.D2, use_jacobian=False)

        flag_obs = True
        flag_state = True
        flag_input = True
        flag_boxes = True
        aghf_wrapper_obscheck.create_composite_ALM_constraints()
        aghf_wrapper_statecheck.create_composite_ALM_constraints()
        aghf_wrapper_inputcheck.create_composite_ALM_constraints()
        aghf_wrapper_boxcheck.create_composite_ALM_constraints()

        for constraint in pset.constraint_list:
            if constraint["type"] == "input":
                aghf_wrapper_inputcheck.add_input_constraints_to_composite(
                    constraint["u_lower"], constraint["u_upper"],
                    constraint["c_cons_input"], constraint["k_cons_input"]
                )
            elif constraint["type"] == "state":
                
                if post_ph2:
                    #
                    # x_lower = -10000000
                    # x_upper = 100000000
                    x_lower = constraint["x_lower"] - 0.00
                    x_upper = constraint["x_upper"] + 0.00
                    aghf_wrapper_statecheck.add_state_constraints_to_composite(
                    x_lower, x_upper,
                    constraint["c_cons_state"], constraint["k_cons_state"]
                    )
                else:
                    aghf_wrapper_statecheck.add_state_constraints_to_composite(
                        constraint["x_lower"], constraint["x_upper"],
                        constraint["c_cons_state"], constraint["k_cons_state"]
                    )
            elif constraint["type"] == "obstacles":
                #
                if post_ph2:
                    # print("BEFORE modification:")
                    # print("Original obstacles_info shape:", constraint["obstacles_info"].shape)
                    # print("Original radius column:", constraint["obstacles_info"][:, -1])
                    obstacles_info = constraint["obstacles_info"].copy(order='F')
                    obstacles_info[:, -1] -= 0.1 # Decrease each obstacle radius by RHS
                    # print("AFTER modification:")
                    # print("Modified radius column:", obstacles_info[:, -1])
                    # print("Are all radii the same?", np.allclose(obstacles_info[:, -1], obstacles_info[0, -1]))
                    # print("#############")
                    # print("Original memory layout:", constraint["obstacles_info"].flags)
                    # print("Copy memory layout:", obstacles_info.flags)
                    # print("#############")
                    # print("Right before C++ call:")
                    # print("Matrix shape:", obstacles_info.shape)
                    # print("All rows:")
                    #
                    aghf_wrapper_obscheck.add_obstacle_constraints_to_composite(
                    obstacles_info,
                    constraint["c_cons_obs"], constraint["k_cons_obs"]
                    )
                else:   
                    aghf_wrapper_obscheck.add_obstacle_constraints_to_composite(
                        constraint["obstacles_info"],
                        constraint["c_cons_obs"], constraint["k_cons_obs"]
                    )
            elif constraint["type"] == "boxes":
                boxes_data = constraint["boxes_data"]
                joint_radii = constraint["joint_radii"]
                #
                #original_dimensions = boxes_data.obstacle_dimensions.copy()
                if post_ph2:
                    # 
                    # for j in range(len(joint_radii)):
                    #     joint_radii[j] -= 0.0001
                    for i in range(len(boxes_data.obstacle_dimensions)):
                        for j in range(len(boxes_data.obstacle_dimensions[i])):
                            boxes_data.obstacle_dimensions[i][j] -= 0.1
                    
                        
                
                box_centers, box_orientations, box_sizes, joint_radii_cpp = \
                    boxes_data.get_box_constraint_format(joint_radii)
                
                aghf_wrapper_boxcheck.add_box_constraints_to_composite(
                    box_centers, box_orientations, box_sizes, joint_radii_cpp,
                    constraint["c_cons_boxes"], constraint["k_cons_boxes"]
                )
        # if post_ph2:           
        #     
        #
        flag_obs = aghf_wrapper_obscheck.constraints_checker(X_fin, Xd_fin)
        #
        # if post_ph2:
        #     
        
        flag_state = aghf_wrapper_statecheck.constraints_checker(X_fin, Xd_fin)
        
        flag_input = aghf_wrapper_inputcheck.constraints_checker(X_fin, Xd_fin)
        #
        flag_boxes = aghf_wrapper_boxcheck.constraints_checker(X_fin, Xd_fin)
        #


        # if isinstance(pset, ParameterSetActivated):
        #     if pset.cons_flag[0]:
        #         print("Setting activated obstacle constraints")
        #         aghf_wrapper_obs.set_activated_obstacles(pset.obs_mat.astype(dtype=np.double, order='F'), pset.c_cons_obs, pset.k_cons_obs)
        #     if pset.cons_flag[1]:
        #         print("Setting activated state constraints")
        #         aghf_wrapper_state.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
        #     if pset.cons_flag[2]:
        #         print("Setting activated input constraints")
        #         aghf_wrapper_input.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)
        #     if pset.cons_flag[6]:
        #         aghf_wrapper_box.set_activated_box_obstacles(
        #             pset.boxes.get_cpp_format("obstacle_centers"),
        #             pset.boxes.get_cpp_format("obstacle_rotations"),
        #             pset.boxes.get_cpp_format("obstacle_dimensions"),
        #             pset.joint_spheres,
        #             pset.c_cons_box,
        #             pset.k_cons_box
        #         )                
            
        #     flag_obs = aghf_wrapper_obs.constraints_checker(X_fin, Xd_fin)
        #     flag_state = aghf_wrapper_state.constraints_checker(X_fin, Xd_fin)
        #     flag_input = aghf_wrapper_input.constraints_checker(X_fin, Xd_fin)
        #     flag_boxes = aghf_wrapper_box.constraints_checker(X_fin, Xd_fin)
        # else:
        #     print("currently check_phase2_solution in run single only works for ParameterSetActivated!")
            
        #
        #boxes_data.obstacle_dimensions = original_dimensions
        if (flag_obs==True) and (flag_state==True) and (flag_input==True) and (flag_boxes==True):
            print("The trajectory is feasible!")
        else:
            print("The trajectory VIOLATES the constraint!")
        
        return flag_obs, flag_state, flag_input, flag_boxes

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
                    res = self.run_single(pset=pset_ph2, use_jacobian=use_jacobian, skip_ph1=skip_ph1)
                    self.store_experiment(res)
            else:
                for pset_ph1 in self.parameter_sets_ph1:
                        for pset_ph2 in self.parameter_sets_ph2:
                            if (pset_ph1.fp_urdf != pset_ph2.fp_urdf) or (pset_ph1.p != pset_ph2.p) or (pset_ph2.scenario_name != pset_ph1.scenario_name):
                                print("two psets dont match, skipped!")
                                continue
                            res = self.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=use_jacobian, skip_ph1=skip_ph1)
                            self.store_experiment(res)


            # for pset_ph1, pset_ph2 in zip(self.parameter_sets_ph1, self.parameter_sets_ph2):
            #         res = self.run_single(pset=pset_ph2, pset_ph1=pset_ph1, use_jacobian=use_jacobian, skip_ph1=skip_ph1)
            #     # 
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
                                print("two psets dont match, skipped!")
                                continue
                    # for pset_ph1, pset_ph2 in zip(self.parameter_sets_ph1, self.parameter_sets_ph2):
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
                # 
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
                    return
                elif force_ph2:
                    print("Phase1 Failed but we are forcing Phase2!")
                    return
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
        import sys; exit(1)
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