import os
import time
import uuid
import copy
import numpy as np

from .parameter_set import ParameterSetBase
from .utils import encode_name

class ResultBase:
    def __init__(self, sol, timeout, type_result, pset: ParameterSetBase, 
                 pset_ph1=None, t_solve_ph1=0, t_solve_ph2=0, t_solve=0, post_ph2_flag_obs=False, 
                 post_ph2_flag_state=False, post_ph2_flag_input=False,
                 post_ph2_flag_boxes=False,action_functional_start_ph1=None, penalty_start_ph1=None, action_functional_with_penalty_start_ph1=None,
                 action_functional_end_ph1=None, penalty_end_ph1=None, action_functional_with_penalty_end_ph1=None,
                 max_g_ph1_ini=None, max_g_ph1_fin=None, max_g_ph2_ini=None, max_g_ph2_fin=None,
                 norm_dps_values_ds_ini=None, norm_dps_values_ds_fin=None, flag_obs_ph1=None, flag_state_ph1=None, flag_input_ph1=None, flag_boxes_ph1=None,
                 # Add the 20 new detailed metrics parameters
                 # Phase 1 ini metrics
                 max_g_box_ph1_ini=None, num_g_box_ph1_ini=None, average_box_vio_ph1_ini=None,
                 max_percentage_state_ph1_ini=None, num_percentage_state_ph1_ini=None,
                 # Phase 1 fin metrics
                 max_g_box_ph1_fin=None, num_g_box_ph1_fin=None, average_box_vio_ph1_fin=None,
                 max_percentage_state_ph1_fin=None, num_percentage_state_ph1_fin=None,
                 # Phase 2 ini metrics
                 max_g_box_ph2_ini=None, num_g_box_ph2_ini=None, average_box_vio_ph2_ini=None,
                 max_percentage_state_ph2_ini=None, num_percentage_state_ph2_ini=None,
                 # Phase 2 fin metrics
                 max_g_box_ph2_fin=None, num_g_box_ph2_fin=None, average_box_vio_ph2_fin=None,
                 max_percentage_state_ph2_fin=None, num_percentage_state_ph2_fin=None,
                 # Phase 1 ini interpolation metrics
                 max_g_box_ph1_ini_interp=None, num_g_box_ph1_ini_interp=None, average_box_vio_ph1_ini_interp=None,
                 max_percentage_state_ph1_ini_interp=None, num_percentage_state_ph1_ini_interp=None,
                 # Phase 1 fin interpolation metrics
                 max_g_box_ph1_fin_interp=None, num_g_box_ph1_fin_interp=None, average_box_vio_ph1_fin_interp=None,
                 max_percentage_state_ph1_fin_interp=None, num_percentage_state_ph1_fin_interp=None,
                 # Phase 2 ini interpolation metrics
                 max_g_box_ph2_ini_interp=None, num_g_box_ph2_ini_interp=None, average_box_vio_ph2_ini_interp=None,
                 max_percentage_state_ph2_ini_interp=None, num_percentage_state_ph2_ini_interp=None,
                 # Phase 2 fin interpolation metrics
                 max_g_box_ph2_fin_interp=None, num_g_box_ph2_fin_interp=None, average_box_vio_ph2_fin_interp=None,
                 max_percentage_state_ph2_fin_interp=None, num_percentage_state_ph2_fin_interp=None,
                 # Phase 1 obs interpolation metrics
                 max_g_obs_ph1_ini_interp=None, num_g_obs_vio_ph1_ini_interp=None, average_obs_vio_ph1_ini_interp=None,
                 max_g_obs_ph1_fin_interp=None, num_g_obs_vio_ph1_fin_interp=None, average_obs_vio_ph1_fin_interp=None,
                 # Phase 2 obs interpolation metrics
                 max_g_obs_ph2_ini_interp=None, num_g_obs_vio_ph2_ini_interp=None, average_obs_vio_ph2_ini_interp=None,
                 max_g_obs_ph2_fin_interp=None, num_g_obs_vio_ph2_fin_interp=None, average_obs_vio_ph2_fin_interp=None):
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
        self.t_solve_ph1 = t_solve_ph1
        self.t_solve_ph2 = t_solve_ph2
        if t_solve != 0:
            self.t_solve = t_solve
        else:
            self.t_solve = t_solve_ph1 + t_solve_ph2
        self.timeout = timeout
        self.type_result = type_result

        self.max_g_ph1_ini = max_g_ph1_ini
        self.max_g_ph1_fin = max_g_ph1_fin
        self.max_g_ph2_ini = max_g_ph2_ini
        self.max_g_ph2_fin = max_g_ph2_fin
        self.action_functional_start_ph1 = action_functional_start_ph1
        self.penalty_start_ph1 = penalty_start_ph1
        self.action_functional_with_penalty_start_ph1 = action_functional_with_penalty_start_ph1
        self.action_functional_end_ph1 = action_functional_end_ph1
        self.penalty_end_ph1 = penalty_end_ph1
        self.action_functional_with_penalty_end_ph1 = action_functional_with_penalty_end_ph1

        self.norm_dps_values_ds_ini = norm_dps_values_ds_ini
        self.norm_dps_values_ds_fin = norm_dps_values_ds_fin
        
        self.post_ph2_flag_obs = post_ph2_flag_obs
        self.post_ph2_flag_state = post_ph2_flag_state
        self.post_ph2_flag_input = post_ph2_flag_input
        self.post_ph2_flag_boxes = post_ph2_flag_boxes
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

        self.flag_obs_ph1=flag_obs_ph1
        self.flag_state_ph1=flag_state_ph1
        self.flag_input_ph1=flag_input_ph1
        self.flag_boxes_ph1 = flag_boxes_ph1
        # Store the 20 new detailed metrics
        # Phase 1 ini metrics
        self.max_g_box_ph1_ini = max_g_box_ph1_ini
        self.num_g_box_ph1_ini = num_g_box_ph1_ini
        self.average_box_vio_ph1_ini = average_box_vio_ph1_ini
        self.max_percentage_state_ph1_ini = max_percentage_state_ph1_ini
        self.num_percentage_state_ph1_ini = num_percentage_state_ph1_ini
        
        # Phase 1 fin metrics
        self.max_g_box_ph1_fin = max_g_box_ph1_fin
        self.num_g_box_ph1_fin = num_g_box_ph1_fin
        self.average_box_vio_ph1_fin = average_box_vio_ph1_fin
        self.max_percentage_state_ph1_fin = max_percentage_state_ph1_fin
        self.num_percentage_state_ph1_fin = num_percentage_state_ph1_fin
        
        # Phase 2 ini metrics
        self.max_g_box_ph2_ini = max_g_box_ph2_ini
        self.num_g_box_ph2_ini = num_g_box_ph2_ini
        self.average_box_vio_ph2_ini = average_box_vio_ph2_ini
        self.max_percentage_state_ph2_ini = max_percentage_state_ph2_ini
        self.num_percentage_state_ph2_ini = num_percentage_state_ph2_ini
        
        # Phase 2 fin metrics
        self.max_g_box_ph2_fin = max_g_box_ph2_fin
        self.num_g_box_ph2_fin = num_g_box_ph2_fin
        self.average_box_vio_ph2_fin = average_box_vio_ph2_fin
        self.max_percentage_state_ph2_fin = max_percentage_state_ph2_fin
        self.num_percentage_state_ph2_fin = num_percentage_state_ph2_fin

        # Phase 1 ini interpolation metrics
        self.max_g_box_ph1_ini_interp = max_g_box_ph1_ini_interp
        self.num_g_box_ph1_ini_interp = num_g_box_ph1_ini_interp
        self.average_box_vio_ph1_ini_interp = average_box_vio_ph1_ini_interp
        self.max_percentage_state_ph1_ini_interp = max_percentage_state_ph1_ini_interp
        self.num_percentage_state_ph1_ini_interp = num_percentage_state_ph1_ini_interp
        
        # Phase 1 fin interpolation metrics
        self.max_g_box_ph1_fin_interp = max_g_box_ph1_fin_interp
        self.num_g_box_ph1_fin_interp = num_g_box_ph1_fin_interp
        self.average_box_vio_ph1_fin_interp = average_box_vio_ph1_fin_interp
        self.max_percentage_state_ph1_fin_interp = max_percentage_state_ph1_fin_interp
        self.num_percentage_state_ph1_fin_interp = num_percentage_state_ph1_fin_interp
        
        # Phase 2 ini interpolation metrics
        self.max_g_box_ph2_ini_interp = max_g_box_ph2_ini_interp
        self.num_g_box_ph2_ini_interp = num_g_box_ph2_ini_interp
        self.average_box_vio_ph2_ini_interp = average_box_vio_ph2_ini_interp
        self.max_percentage_state_ph2_ini_interp = max_percentage_state_ph2_ini_interp
        self.num_percentage_state_ph2_ini_interp = num_percentage_state_ph2_ini_interp
        
        # Phase 2 fin interpolation metrics
        self.max_g_box_ph2_fin_interp = max_g_box_ph2_fin_interp
        self.num_g_box_ph2_fin_interp = num_g_box_ph2_fin_interp
        self.average_box_vio_ph2_fin_interp = average_box_vio_ph2_fin_interp
        self.max_percentage_state_ph2_fin_interp = max_percentage_state_ph2_fin_interp
        self.num_percentage_state_ph2_fin_interp = num_percentage_state_ph2_fin_interp

        # Phase 1 obs interpolation metrics
        self.max_g_obs_ph1_ini_interp = max_g_obs_ph1_ini_interp
        self.num_g_obs_vio_ph1_ini_interp = num_g_obs_vio_ph1_ini_interp
        self.average_obs_vio_ph1_ini_interp = average_obs_vio_ph1_ini_interp
        self.max_g_obs_ph1_fin_interp = max_g_obs_ph1_fin_interp
        self.num_g_obs_vio_ph1_fin_interp = num_g_obs_vio_ph1_fin_interp
        self.average_obs_vio_ph1_fin_interp = average_obs_vio_ph1_fin_interp
        
        # Phase 2 obs interpolation metrics
        self.max_g_obs_ph2_ini_interp = max_g_obs_ph2_ini_interp
        self.num_g_obs_vio_ph2_ini_interp = num_g_obs_vio_ph2_ini_interp
        self.average_obs_vio_ph2_ini_interp = average_obs_vio_ph2_ini_interp
        self.max_g_obs_ph2_fin_interp = max_g_obs_ph2_fin_interp
        self.num_g_obs_vio_ph2_fin_interp = num_g_obs_vio_ph2_fin_interp
        self.average_obs_vio_ph2_fin_interp = average_obs_vio_ph2_fin_interp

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