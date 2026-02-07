import os
import time
import uuid
import copy
import numpy as np

from .parameter_set import ParameterSetBase
from .utils import encode_name

class ResultBase:
    def __init__(self, sol, timeout, type_result, pset: ParameterSetBase, 
                 s_truncate_ph1=-1, s_truncate_ph2=-1, stop_criteria_value=-1, stop_criteria_type="None",
                 pset_ph1=None, t_solve_ph1=0, t_solve_ph2=0, t_solve=0, post_ph2_flag_obs=False, 
                 post_ph2_flag_state=False, post_ph2_flag_input=False,
                 post_ph2_flag_boxes=False, post_ph2_stats=None, post_ph1_stats=None, sol_ph1=None):
        """
        Initializes the ResultBase class.

        Args:
            - sol (np.ndarray): Solution array.
            - t_solve (float): Time taken to solve the problem.
            - timeout (float): Timeout value.
            - type_result (ResultType): Type of the result.
            - pset (ParameterSetBase): An instance of ParameterSetBase containing the parameters for the result.
            - pset (ParameterSetBase): parameter set for phase 1

        Returns:
            - None
        """
        
        if pset_ph1 is None:
            pset_ph1 = copy.deepcopy(pset)
        
        # Verify that pset_ph1 and pset are consistent
        if (pset_ph1.p != pset.p) or (pset_ph1.N != pset.N) or (not np.array_equal(pset_ph1.X0, pset.X0)) or (not np.array_equal(pset_ph1.Xf, pset.Xf)) or (pset_ph1.scenario_name != pset.scenario_name):
            raise ValueError("pset_ph1 and pset are not consistent(difference in p or N or X0 or Xf)")        
                
        self.sol = sol
        self.sol_ph1 = sol_ph1
        self.post_ph1_stats = post_ph1_stats
        self.t_solve_ph1 = t_solve_ph1
        self.t_solve_ph2 = t_solve_ph2
        if t_solve != 0:
            self.t_solve = t_solve
        else:
            self.t_solve = t_solve_ph1 + t_solve_ph2
        self.timeout = timeout
        self.type_result = type_result

        self.s_truncate_ph1 = s_truncate_ph1
        self.s_truncate_ph2 = s_truncate_ph2
        self.stop_criteria_value = stop_criteria_value
        self.stop_criteria_type = stop_criteria_type


        self.post_ph2_flag_obs = post_ph2_flag_obs
        self.post_ph2_flag_state = post_ph2_flag_state
        self.post_ph2_flag_input = post_ph2_flag_input
        self.post_ph2_flag_boxes = post_ph2_flag_boxes
        self.post_ph2_stats = post_ph2_stats
        # any parameter set will always have this values
        self.name = pset.name
        self.p = pset.p
        self.s_max = pset.s_max
        self.k = pset.k
        self.abs_tol = pset.abs_tol
        self.rel_tol = pset.rel_tol
        self.method_name = pset.method_name
        self.max_steps = pset.max_steps
        self.ns_points = pset.ns_points
        self.N = pset.N
        self.j_type = pset.j_type
        self.fp_urdf = pset.fp_urdf
        self.X0 = pset.X0
        self.Xf = pset.Xf
        self.init_ps_values = pset.init_ps_values
        self.cheb_t = pset.cheb_t
        self.D = pset.D
        self.D2 = pset.D2
        self.s_span = pset.s_span
        self.pset = pset
        self.pset_ph1 = pset_ph1

        if hasattr(pset, "fp_world"):
            self.fp_world = pset.fp_world
            self.fp_trail = pset.fp_trail
            self.data_world = pset.data_world
            self.data_trail = pset.data_trail
            self.obstacles = pset.obstacles
            self.num_obstacles = pset.num_obstacles
            self.obs_tau = pset.obs_tau
        
        if hasattr(pset, "k_cons"):
            self.c_cons = pset.c_cons
            self.k_cons = pset.k_cons
        
        if hasattr(pset, "obs_mat"):
            self.obs_mat = pset.obs_mat
        
        if hasattr(pset, "scenario_name"):
            self.scenario_name = pset.scenario_name
        
        self.constraint_parameter_names = [
            "c_cons_state",
            "k_cons_state",
            # "x_lower_state",
            # "x_upper_state",
            "c_cons_input",
            "k_cons_input",
            # "u_lower_input",
            # "u_upper_input",
            "c_cons_contact",
            "k_cons_contact",
            "k_cons_traj_tracking",
            "time_scaling_factor",            
        ]
        for constraint_param_name in self.constraint_parameter_names:
            if hasattr(pset, constraint_param_name):
                value = getattr(pset, constraint_param_name)
                setattr(self, constraint_param_name, value)
                
    # def generate_uniquename(self):
    #     """
    #     Generates a unique name for the result based on its attributes.

    #     This function creates a unique name string by concatenating the values of specific attributes of the result object.
    #     Args:
    #         - self (ResultBase): The instance of the ResultBase class.

    #     Returns:
    #         - str: A unique name string generated from the result's attributes.
    #     """

    #     data_include_base = ["name", "p", "s_max", "k", "abs_tol", "rel_tol", "method_name", "N",
    #                          "t_solve"]
    #     # data_include_extra = ["fp_urdf"]
    #     # data_include_obs = ["fp_world", "num_obstacles", "obs_tau"]

    #     elems = []
    #     for attr_name in data_include_base:
    #         if attr_name == "t_solve":
    #             str_val = f"{attr_name}={round(getattr(self, attr_name), 3) }"
    #             elems.append(str_val)
    #         else:
    #             str_val = f"{attr_name}={getattr(self, attr_name) }"
    #             elems.append(str_val)                
        
    #     fn_urdf = os.path.basename(self.fp_urdf)
    #     elems.append(f"fn_urdf={fn_urdf}")

    #     if hasattr(self, "fp_world"):
    #         fn_world = os.path.basename(self.fp_world)
    #         elems.append(f"fn_world={fn_world}")
    #         elems.append(f"num_obstacles={self.num_obstacles}")
    #         elems.append(f"obs_tau={self.obs_tau}")
        
    #     if hasattr(self, "c_cons"):
    #         elems.append(f"c_cons={self.c_cons}")
    #         elems.append(f"k_cons={self.k_cons}")

    #     if hasattr(self, "scenario_name"):
    #         elems.append(f"scenario_name={self.scenario_name}")
            
    #     for constraint_param_name in self.constraint_parameter_names:
    #         if hasattr(self, constraint_param_name):
    #             elems.append(f"{constraint_param_name}={getattr(self, constraint_param_name)}")

    #     uniquename = encode_name( "-".join(elems) )

    #     return uniquename
    
    def generate_uniquename(self):
        """
        Generates a unique name based on the current time.
        Implemented to ensure no name conflicts, even when running in parallel.

        Args:
            - self (ResultBase): The instance of the ResultBase class.

        Returns:
            - str: A unique name string generated.
        """
        # Use the current time in nanoseconds for high precision
        timestamp = int(time.time() * 1e9)
        
        # Combine with a UUID for guaranteed uniqueness
        unique_id = uuid.uuid4()
        
        # Create the unique name
        unique_name = f"name={timestamp}_{unique_id}"
        
        return unique_name