from .constants import MINIMUM_S_SPAN
from .cheb import Cheb
from .boxes import Boxes

import ipdb
from dataclasses import fields
from itertools import product
import numpy as np
import ipdb
import copy
import hashlib




                                    
class ParameterSetBase(Cheb):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, min_acc_val=None, IC_type = None, q_traj=None, scenario_name=None):   
        """
        Initializes the ParameterSet class.

        Args:
            - p (int): Number of Chebyshev nodes.
            - N (int): Number of links (joint angles dimension).
            - X0 (np.ndarray): Initial state vector (2*N, 1).
            - Xf (np.ndarray): Final state vector (2*N, 1).
            - name (str): Name of the run.
            - s_max (float): Maximum value of s.
            - k (int): Penalty parameter.
            - abs_tol (float): Absolute tolerance for the ODE solver.
            - rel_tol (float): Relative tolerance for the ODE solver.
            - method_name (str): Name of the ODE solver method.
            - max_steps (int): Maximum number of steps for the ODE solver.
            - ns_points (int): Number of sample points.
            - j_type (np.ndarray): Joint type array (2*N, 1).
            - fp_urdf (str): File path to the URDF file.
            - IC_type (str, optional): Initial condition type. Default is None.
            - q_traj (np.ndarray, optional): Trajectory matrix. Default is None.
            - scenario_name (str, optional): Name of the scenario. Default is None.

        Returns:
            - None
        """
        super().__init__(p, N, X0, Xf)
        self.name = name
        self.s_max = s_max
        self.k = k
        self.abs_tol = abs_tol
        self.rel_tol = rel_tol
        self.method_name = method_name
        self.max_steps = max_steps
        self.ns_points = ns_points
        self.j_type = j_type
        self.fp_urdf = fp_urdf
        self.IC_type = IC_type
        self.scenario_name = scenario_name
        self.min_acc_val = min_acc_val
        
        # Generate initial trajectory(line)
        if (self.IC_type is None):
            self.init_ps_values = self.generate_ps_traj_line()
        elif self.IC_type == 'low_acc':
            self.init_ps_values = self.generate_ps_traj_min_accel_v2()
            print('LP solved for initial acceleration initial condition')
        elif self.IC_type == "low_acc_constrained":
            self.init_ps_values = self.generate_ps_traj_min_accel_v3(min_acc_val)
        elif self.IC_type == "straight_line_no_manifold":
            self.init_ps_values = self.generate_ps_traj_line_no_manifold()
        else:
            raise ValueError(f"IC_type: {self.IC_type} not recognized")
        
        #compute s_span    
        self.s_span = self._compute_s_span()

        # update init_ps_values to match q_traj
        if q_traj is not None:
            self.q_traj = q_traj
            # print("here in q_traj")
            self.init_ps_values = self.generate_ps_traj_from_q_traj(q_traj)
            self.validate_initial_trajectory()
        

    
    def __str__(self):
        return self.generate_info_string()
    
    def validate_initial_trajectory(self):
        """
        Validates that the initial trajectory `q_traj` satisfies the boundary conditions given in `X0` and `Xf`.

        Args:
            - self (ParameterSet): The instance of the ParameterSet class.

        Returns:
            - None

        Raises:
            - AssertionError: If the start of `q_traj` does not match `X0` or the end of `q_traj` does not match `Xf`.
        """
        # validates that the initial trajectory q_traj satisfies the BCs given in X0, Xf
        q_start_bc = self.X0[ 0 : self.N, 0].reshape(-1)
        q_end_bc = self.Xf[ 0 : self.N, 0].reshape(-1)

        q_end_sto = self.q_traj[-1, :].reshape(-1)
        q_start_sto = self.q_traj[0, :].reshape(-1)

        np.testing.assert_almost_equal(q_start_bc, q_start_sto, 
                                       err_msg="`q_traj` start doesn't match X0")
        np.testing.assert_almost_equal(q_end_bc, q_end_sto,
                                       err_msg="`q_traj` end doesn't match Xf")


    @classmethod
    def create_instance_from_result(cls, result):
        """
        Creates an instance of the ParameterSet class from a ResultBase instance.

        Args:
            - result (ResultBase): An instance of ResultBase containing the parameters for the ParameterSet.

        Returns:
            - ParameterSet: An instance of the ParameterSet class initialized with the parameters from the result.
        """
        if hasattr(result, 'scenario_name'):
            return cls(p=result.p, N=result.N, X0=result.X0, Xf=result.Xf, name=result.name, 
                    s_max=result.s_max, k=result.k,  abs_tol=result.abs_tol, 
                    rel_tol=result.rel_tol, method_name=result.method_name, 
                    max_steps=result.max_steps, ns_points=result.ns_points, j_type=result.j_type, 
                    fp_urdf=result.fp_urdf, scenario_name=result.scenario_name)
        else:
            return cls(p=result.p, N=result.N, X0=result.X0, Xf=result.Xf, name=result.name, 
                    s_max=result.s_max, k=result.k,  abs_tol=result.abs_tol, 
                    rel_tol=result.rel_tol, method_name=result.method_name, 
                    max_steps=result.max_steps, ns_points=result.ns_points, j_type=result.j_type, 
                    fp_urdf=result.fp_urdf)            

    def _compute_s_span(self):
        """
        Computes the span of the parameter `s` using a logarithmic scale.

        This method generates a span of `s` values starting from `MINIMUM_S_SPAN` to `self.s_max` 
        using a logarithmic scale with `self.ns_points` number of points. The span starts with 0 
        and then includes the logarithmically spaced values.

        Args:
            - self (ParameterSet): The instance of the ParameterSet class.

        Returns:
            - np.ndarray: An array containing the span of `s` values.
        """
        s_span = np.logspace(np.log10(MINIMUM_S_SPAN), np.log10(self.s_max), num=self.ns_points)
        return np.concatenate( ([0], s_span ) )
    
    def generate_info_string(self):
        """
        Generates a string containing the names and values of all fields in the ParameterSet instance.

        Args:
            - self (ParameterSet): The instance of the ParameterSet class.

        Returns:
            - str: A string containing the names and values of all fields, formatted as "field_name: field_value".
        """
        info_list = []
        for field in fields(self):
            field_name = field.name
            field_value = getattr(self, field_name)
            info_list.append(f"{field_name}: {field_value}")
        return ", ".join(info_list)

class ParameterSetActivatedState(ParameterSetBase):
    """
    Initializes the ParameterSet class for trajectory generation problems with state constraints.

    Args:
        - p (int): Degree of the polynomial.
        - N (int): Number of bodies.
        - X0 (np.ndarray): Initial state vector (2*N, 1).
        - Xf (np.ndarray): Final state vector (2*N, 1).
        - name (str): Name of the parameter set.
        - s_max (float): Maximum arc length.
        - k (int): Penalty parameter.
        - abs_tol (float): Absolute tolerance for the ODE solver.
        - rel_tol (float): Relative tolerance for the ODE solver.
        - method_name (str): Name of the ODE solver method.
        - max_steps (int): Maximum number of steps for the ODE solver.
        - ns_points (int): Number of sample points.
        - j_type (np.ndarray): Joint type array (2*N, 1).
        - fp_urdf (str): File path to the URDF file.
        - c_cons (float): Constraint activation function coefficient controlling how sharply the penalty activates upon constraint violation.
        - k_cons (float): Constraint penalty parameter.
        - x_lower (np.ndarray): Lower bounds for the state constraints.
        - x_upper (np.ndarray): Upper bounds for the state constraints.
        - q_traj (np.ndarray, optional): Trajectory matrix. Default is None.

    Returns:
        - None
    """
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, c_cons, k_cons, x_lower, x_upper, q_traj=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                         ns_points, j_type, fp_urdf, q_traj=q_traj)
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.x_lower = x_lower
        self.x_upper = x_upper
    
    def __str__(self):
        return "ParameterSetActivatedState"

class ParameterSetPositionTracking(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                    ns_points, j_type, fp_urdf, c_cons, k_cons, q_traj_ref, q_traj=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                         ns_points, j_type, fp_urdf, q_traj=q_traj)
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.q_traj_ref = q_traj_ref
    
    def __str__(self):
        return "ParameterSetPositionTracking"
        

class ParameterSetActivatedInput(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                 ns_points, j_type, fp_urdf, c_cons, k_cons, u_lower, u_upper, q_traj=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                         ns_points, j_type, fp_urdf, q_traj=q_traj)
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.u_lower = u_lower
        self.u_upper = u_upper

    def __str__(self):
        return "ParameterSetActivatedInput"

class ParameterSetActivatedInputEndpoint(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                 ns_points, j_type, fp_urdf, c_cons, k_cons, u_lower, u_upper, q_traj=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                         ns_points, j_type, fp_urdf, q_traj=q_traj)
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.u_lower = u_lower
        self.u_upper = u_upper

    def __str__(self):
        return "ParameterSetActivatedInputEndpoint"
    
class ParameterSetState(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, x_lower, x_upper, obs_tau, IC_type=None, q_traj=None, 
                 scenario_name=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, IC_type, q_traj, scenario_name)
        self.x_lower = x_lower
        self.x_upper = x_upper
        self.obs_tau = obs_tau
    
    def __str__(self):
        return "ParameterSetState"


class ParameterSetActivatedInputALM(ParameterSetBase):
    """
    Parameter set for Augmented Lagrangian Method with input constraints.
    Extends ParameterSetActivatedInput to include multiplier initialization and warm start.
    """

    def __init__ (self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                 ns_points, j_type, fp_urdf, c_cons, k_cons, u_lower, u_upper, 
                 mu_warm_start=None, IC_type=None, q_traj=None, scenario_name=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                        max_steps, ns_points, j_type, fp_urdf, IC_type=IC_type, 
                        q_traj=q_traj, scenario_name=scenario_name)
        # ALM-specific parameters
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.u_lower = u_lower
        self.u_upper = u_upper
        self.mu_warm_start = mu_warm_start
        self.n_input_constraints = 2 * N  # Upper + lower for each joint
        self.n_states = 2 * N              # Position + velocity for each joint
        self.total_dim = self.n_states + self.n_input_constraints
        # Override init_ps_values to include multipliers
        self.init_ps_values = self._generate_ps_values_with_multipliers()
    
    def decode_mu(self, mu_full):
        """
        Convert full multiplier trajectory to ps_values format.
        Same pattern as decode() but for multipliers.
        
        Args:
            mu_full: np.ndarray: [p+1, n_multipliers] full multiplier trajectory
        
        Returns:
            mu_ps_values: np.ndarray: [(p-1)*n_multipliers, 1] ps_values format
        """
        
        # Remove boundary rows (first and last), same as decode does
        mu_interior = mu_full[1:-1, :]  # [p-1, n_multipliers]
        
        # Flatten to ps_values format  
        mu_ps_values = mu_interior.T.flatten().reshape(-1, 1)
        
        return mu_ps_values
    def _generate_ps_values_with_multipliers(self):
        #Initialize states and multipliers
        # Get base trajectory from parent class
        # Get base state trajectory from parent class methods
        if self.IC_type is None:
            base_ps_values = self.generate_ps_traj_line()
        elif self.IC_type == 'low_acc':
            base_ps_values = self.generate_ps_traj_min_accel_v2()
        elif self.IC_type == "low_acc_constrained":
            base_ps_values = self.generate_ps_traj_min_accel_v3(self.min_acc_val)
        elif self.IC_type == "straight_line_no_manifold":
            base_ps_values = self.generate_ps_traj_line_no_manifold()
        else:
            raise ValueError(f"IC_type: {self.IC_type} not recognized")
        
        # Initialize multipliers
        if self.mu_warm_start is not None:
            # Use provided warm start
            if self.mu_warm_start.shape != (self.n_input_constraints, self.p):
                raise ValueError(f"mu_warm_start shape {self.mu_warm_start.shape} "
                               f"doesn't match expected {(self.n_input_constraints, self.p)}")
            mu_ps_values = self.mu_warm_start.copy()
            print(f"Using warm start multipliers with shape {mu_ps_values.shape}")
        else:
            # Cold start - small random positive values
            np.random.seed(42)  # For reproducibility
            mu_ps_matrix = 0.0* np.random.rand(self.p + 1, self.n_input_constraints)
            print(f"Cold start: initialized {self.n_input_constraints} multipliers")

        #  Use decode to convert to ps_values format (same as states)
        mu_ps_values = self.decode_mu(mu_ps_matrix)  # Should give [24, 1]
    
        print(f"Multiplier ps_values shape: {mu_ps_values.shape}")
    
        # Now both are the same format and can be vstacked
        combined_ps_values = np.vstack([base_ps_values, mu_ps_values])  # [48, 1]
        
        print(f"Total ps_values shape: {combined_ps_values.shape}")
        print(f"  - States: {base_ps_values.shape}")
        # print(f"  - Multipliers: {mu_ps_values.shape}")
        
        return combined_ps_values

        
        
    def get_dimensions(self):
        """Return dimension information for easy access"""
        return {
            'n_states': self.n_states,
            'n_multipliers': self.n_input_constraints,
            'total_dim': self.total_dim,
            'p': self.p,
            'N': self.N
        }

    def extract_states_and_multipliers(self, ps_values):
        """Extract state and multiplier components from ps_values"""
        if ps_values.shape[0] != self.total_dim:
            raise ValueError(f"ps_values shape {ps_values.shape} doesn't match total_dim {self.total_dim}")
        
        states = ps_values[:self.n_states, :]      # First 2*N rows
        multipliers = ps_values[self.n_states:, :] # Last 2*N rows
        
        return states, multipliers
    
    def extract_final_multipliers(self, solution_matrix):
        """Extract final multiplier values from solution for warm start"""
        # Solution matrix shape: [ns_points, total_dim]
        # Final multipliers are in the last 2*N rows of the final solution
        final_solution = solution_matrix[-1, :]  # Last time point
        mu_final = final_solution[2*self.N:].reshape(self.n_input_constraints, -1)
        mu_warm = np.tile(mu_final, (1, self.p))
        return mu_warm
    
    def create_warm_start_copy(self, previous_result, new_name_suffix="_warm"):
        """Create a new parameter set with warm start from previous solution"""
        mu_warm = self.extract_final_multipliers(previous_result.sol)
        
        return ParameterSetActivatedInputALM(
            p=self.p, N=self.N, X0=self.X0, Xf=self.Xf, 
            name=self.name + new_name_suffix,
            s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, 
            method_name=self.method_name, max_steps=self.max_steps, ns_points=self.ns_points,
            j_type=self.j_type, fp_urdf=self.fp_urdf,
            c_cons=self.c_cons, k_cons=self.k_cons, u_lower=self.u_lower, u_upper=self.u_upper,
            mu_warm_start=mu_warm, IC_type=self.IC_type, q_traj=self.q_traj, 
            scenario_name=self.scenario_name
        )
    def __str__(self):
        return "ParameterSetActivatedInputALM"

class ParameterSetActivatedCompositeALM(ParameterSetBase):
    """
    Parameter set for Augmented Lagrangian Method with multiple constraint types.
    Supports any combination of input, state, and obstacle constraints, hopefully
    """
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                 ns_points, j_type, fp_urdf, constraint_list, 
                 mu_warm_start=None, IC_type=None, q_traj=None, scenario_name=None,
                 use_interpolation=False, n_interpolation=0): #DO NOT USE INTERPOLATION PENALTIES
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                        max_steps, ns_points, j_type, fp_urdf, IC_type=IC_type, 
                        q_traj=q_traj, scenario_name=scenario_name)
        
        self.constraint_list = constraint_list
        self.mu_warm_start = mu_warm_start
        self.use_interpolation = use_interpolation  
        self.n_interpolation = n_interpolation     
        self._calculate_dimensions()

        # Store constraint metadata for easy access
        self._setup_constraint_metadata()
        # print(f"Composite ALM setup:")
        # print(f"  - Constraint types: {len(self.constraint_list)}")
        # print(f"  - Total constraints: {self.n_total_constraints}")
        # print(f"  - State dimensions: {self.n_states}")
        # print(f"  - Total dimensions: {self.total_dim}")

        self.init_ps_values = self._generate_ps_values_with_multipliers()
    def _calculate_dimensions(self):
        """Calculate all dimension information from constraint list"""
        self.n_states = 2 * self.N  # Always position + velocity for each joint
        self.n_total_constraints = 0

        # Count constraints for each type
        self.n_input_constraints = 0
        self.n_state_constraints = 0 
        self.n_obstacle_constraints = 0
        self.n_box_constraints = 0
        self.n_DFC = 0

        for constraint in self.constraint_list:
            if constraint["type"] == "input":
                count = 2 * self.N  # Upper + lower for each joint
                self.n_input_constraints += count
            elif constraint["type"] == "state":
                count = 4 * self.N  # Upper + lower for each state 
                self.n_state_constraints += count
            elif constraint["type"] == "obstacles":
                num_obstacles = constraint["obstacles_info"].shape[0]
                count = self.N * num_obstacles  #  frames per obstacle for double pendulum
                self.n_obstacle_constraints += count
            elif constraint["type"] == "boxes":
                num_boxes = len(constraint["boxes_data"].obstacle_centers)
                count = self.N * num_boxes  # Same as obstacles: N frames × num_boxes 
                self.n_box_constraints += count
            elif constraint["type"] == "DF":
                count = (self.n_states -  self.N)
                self.n_DFC += count
            else:
                raise ValueError(f"Unknown constraint type: {constraint['type']}")
            
            self.n_total_constraints += count

        print(f"Pre interpolation addons, we have",self.n_total_constraints,"number of constraints")
        if self.use_interpolation:
            # Same constraint types at each interpolation pointp
            self.n_interp_constraints_per_point = self.n_total_constraints
            self.n_interp_constraints_total = self.n_interpolation * self.n_interp_constraints_per_point
            print(f"POST interpolation addons, we have",self.n_interp_constraints_total,"number of INTERPOLATION constraints")
        else:
            self.n_interp_constraints_per_point = 0
            self.n_interp_constraints_total = 0
        self.total_dim = self.n_states + self.n_total_constraints
    
    def _setup_constraint_metadata(self):
        """Create metadata for constraint indexing and access"""
        self.constraint_metadata = []
        current_index = 0

        for i, constraint in enumerate(self.constraint_list):
            constraint_type = constraint["type"]

            if constraint_type == "input":
                count = 2 * self.N
            elif constraint_type == "state":
                count = 4 * self.N
            elif constraint_type == "obstacles":
                count = self.N * constraint["obstacles_info"].shape[0]
            elif constraint_type == "boxes":  # NEW
                count = self.N * len(constraint["boxes_data"].obstacle_centers)
            elif constraint_type == "DF":
                count = self.n_states - self.N
            
            metadata = {
                "type": constraint_type,
                "start_index": current_index,
                "count": count,
                "end_index": current_index + count,
                "constraint_config": constraint
            }

            self.constraint_metadata.append(metadata)
            current_index += count
    
    def decode_mu(self, mu_full):
        """Convert full multiplier trajectory to ps_values format"""
        mu_interior = mu_full[1:-1, :]  # [p-1, n_total_constraints]
        mu_ps_values = mu_interior.T.flatten().reshape(-1, 1)
        return mu_ps_values
    
    def _generate_ps_values_with_multipliers(self):
        """Initialize states and multipliers for composite system"""
        
        # Get base state trajectory from parent class
        if self.IC_type is None:
            base_ps_values = self.generate_ps_traj_line()
        elif self.IC_type == 'low_acc':
            base_ps_values = self.generate_ps_traj_min_accel_v2()
        elif self.IC_type == "low_acc_constrained":
            base_ps_values = self.generate_ps_traj_min_accel_v3(self.min_acc_val)
        elif self.IC_type == "straight_line_no_manifold":
            base_ps_values = self.generate_ps_traj_line_no_manifold()
        else:
            raise ValueError(f"IC_type: {self.IC_type} not recognized")
        
        # Initialize multipliers
        if self.mu_warm_start is not None:
            # Use provided warm start
            if self.mu_warm_start.shape != (self.n_total_constraints, self.p):
                raise ValueError(f"mu_warm_start shape {self.mu_warm_start.shape} "
                               f"doesn't match expected {(self.n_total_constraints, self.p)}")
            mu_cheby_ps_matrix = self.mu_warm_start.copy()
            print(f"Using warm start multipliers with shape {mu_cheby_ps_matrix.shape}")
        else:
            # Cold start - small random positive values
            
            #mu_ps_matrix =  0.0*np.random.rand(self.p + 1, self.n_total_constraints) #keep it zero
            mu_cheby_ps_matrix = np.zeros((self.p + 1, self.n_total_constraints))
            print(f"Cold start: initialized {self.n_total_constraints} multipliers")
        
        # Convert to ps_values format
        mu_cheby_ps_values = self.decode_mu(mu_cheby_ps_matrix)
        # NEW: Initialize interpolation multipliers
        if self.use_interpolation:
            # Interpolation multipliers: one set per interpolation point
            # Shape: (n_interpolation × n_interp_constraints_per_point)
            mu_interp_matrix = np.zeros((self.n_interpolation, self.n_interp_constraints_per_point))
            mu_interp_ps_values = mu_interp_matrix.flatten(order='C').reshape(-1, 1)
            print(f"Initialized {self.n_interp_constraints_total} interpolation multipliers") #WARNING: Unsure about this
            
        else:
            mu_interp_ps_values = np.zeros((0, 1))  # Empty array
        
        #print(f"Multiplier ps_values shape: {mu_ps_values.shape}")
        
        # Combine states and multipliers
        combined_ps_values = np.vstack([base_ps_values, mu_cheby_ps_values,mu_interp_ps_values])
        
        print(f"Total ps_values shape: {combined_ps_values.shape}")
        print(f"  - States: {base_ps_values.shape}")
        print(f"  - Multipliers(chebyshev): {mu_cheby_ps_values.shape}")
        print(f"  - Multipliers(interp): {mu_interp_ps_values.shape}") ##hmmm.....
        
        return combined_ps_values
    
    def get_dimensions(self):
        """Return dimension information for easy access"""
        return {
        'n_states': self.n_states,
        'n_multipliers': self.n_total_constraints,  # ← RENAMED from n_multipliers
        'n_multipliers_interp': self.n_interp_constraints_total,  # ← NEW
        'n_interp_constraints_per_point': self.n_interp_constraints_per_point,  # ← NEW
        'n_interpolation': self.n_interpolation,  # ← NEW
        'use_interpolation': self.use_interpolation,  # ← NEW
        'total_dim': self.total_dim,
        'p': self.p,
        'N': self.N,
        'n_input_constraints': self.n_input_constraints,
        'n_state_constraints': self.n_state_constraints,
        'n_obstacle_constraints': self.n_obstacle_constraints,
        'constraint_metadata': self.constraint_metadata
        }

    def extract_states_and_multipliers(self, ps_values):
        """Extract state and multiplier components from ps_values"""
        if ps_values.shape[0] != self.total_dim:
            raise ValueError(f"ps_values shape {ps_values.shape} doesn't match total_dim {self.total_dim}")
        
        states = ps_values[:self.n_states, :]
        
        if self.use_interpolation:
            n_mu_cheby = self.n_total_constraints
            mu_cheby = ps_values[self.n_states:self.n_states + n_mu_cheby, :]
            mu_interp = ps_values[self.n_states + n_mu_cheby:, :]
            return states, mu_cheby, mu_interp
        else:
            mu_cheby = ps_values[self.n_states:, :]
            return states, mu_cheby, None
    
    def extract_multipliers_by_type(self, multipliers):
        """Extract multipliers by constraint type for analysis"""
        results = {}
        
        for metadata in self.constraint_metadata:
            constraint_type = metadata["type"]
            start_idx = metadata["start_index"]
            end_idx = metadata["end_index"]
            
            type_multipliers = multipliers[start_idx:end_idx, :]
            
            if constraint_type not in results:
                results[constraint_type] = []
            results[constraint_type].append(type_multipliers)
        
        return results
    
    def extract_final_multipliers(self, solution_matrix):
        """Extract final multiplier values from solution for warm start"""
        final_solution = solution_matrix[-1, :]  # Last time point
        mu_final = final_solution[self.n_states:].reshape(self.n_total_constraints, -1)
        mu_warm = np.tile(mu_final, (1, self.p))
        return mu_warm
    
    def create_warm_start_copy(self, previous_result, new_name_suffix="_warm"):
        """Create a new parameter set with warm start from previous solution"""
        mu_warm = self.extract_final_multipliers(previous_result.sol)
        
        return ParameterSetActivatedCompositeALM(
            p=self.p, N=self.N, X0=self.X0, Xf=self.Xf, 
            name=self.name + new_name_suffix,
            s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, 
            method_name=self.method_name, max_steps=self.max_steps, ns_points=self.ns_points,
            j_type=self.j_type, fp_urdf=self.fp_urdf,
            constraint_list=self.constraint_list,  # Reuse same constraints
            mu_warm_start=mu_warm, IC_type=self.IC_type, q_traj=self.q_traj, 
            scenario_name=self.scenario_name
        )
    
    def print_constraint_summary(self):
        """Print a detailed summary of all constraints"""
        print(f"\n=== Constraint Summary for {self.name} ===")
        print(f"Total constraint types: {len(self.constraint_list)}")
        print(f"Total constraints: {self.n_total_constraints}")
        print()
        
        for i, metadata in enumerate(self.constraint_metadata):
            constraint = metadata["constraint_config"]
            print(f"Constraint {i+1}: {metadata['type'].upper()}")
            print(f"  Indices: {metadata['start_index']} to {metadata['end_index']-1} ({metadata['count']} constraints)")
            
            if metadata['type'] == 'input':
                print(f"  u_lower: {constraint['u_lower'].flatten()}")
                print(f"  u_upper: {constraint['u_upper'].flatten()}")
            elif metadata['type'] == 'state':
                print(f"  x_lower: {constraint['x_lower'].flatten()}")
                print(f"  x_upper: {constraint['x_upper'].flatten()}")
            elif metadata['type'] == 'obstacles':
                print(f"  obstacles: {constraint['obstacles_info'].shape[0]} obstacles")
                for j, obs in enumerate(constraint['obstacles_info']):
                    print(f"    Obstacle {j+1}: center=({obs[0]:.2f}, {obs[1]:.2f}, {obs[2]:.2f}), radius={obs[3]:.2f}")
            elif metadata['type'] == 'boxes':
                boxes_data = constraint['boxes_data']
                print(f"  boxes: {boxes_data.n_obs} boxes")
                for j in range(boxes_data.n_obs):
                    center = boxes_data.obstacle_centers[j]
                    dims = boxes_data.obstacle_dimensions[j]
                    print(f"    Box {j+1}: center=({center[0]:.2f}, {center[1]:.2f}, {center[2]:.2f}), dims=({dims[0]:.2f}×{dims[1]:.2f}×{dims[2]:.2f})")
            
            
            print()
        
        def __str__(self):
            return f"ParameterSetActivatedCompositeALM({len(self.constraint_list)} types, {self.n_total_constraints} constraints)"

class ParameterSetActivatedStateLimitsALM(ParameterSetBase):
    """
    Parameter set for Augmented Lagrangian Method with state limit constraints.
    Extends ParameterSetBase to include multiplier initialization and warm start for state limits.
    """
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                 ns_points, j_type, fp_urdf, c_cons, k_cons, state_lower, state_upper, 
                 mu_warm_start=None, IC_type=None, q_traj=None, scenario_name=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                        max_steps, ns_points, j_type, fp_urdf, IC_type=IC_type, 
                        q_traj=q_traj, scenario_name=scenario_name)
        # ALM-specific parameters
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.state_lower = state_lower  # [4 × 1] state limits
        self.state_upper = state_upper  # [4 × 1] state limits
        self.mu_warm_start = mu_warm_start
        # Calculate constraint dimensions
        self.n_state_constraints = 4 * N  # 2 bounds per state (4 states × 2 = 8 for double pendulum)
        self.n_states = 2 * N  # Position + velocity for each joint
        self.total_dim = self.n_states + self.n_state_constraints
        print(f"State constraints setup:")
        print(f"  - Number of states: {2 * N}")
        print(f"  - State constraints per state: 2 (upper/lower)")
        print(f"  - Total state constraints: {self.n_state_constraints}")
        print(f"  - State dimensions: {self.n_states}")
        print(f"  - Total dimensions: {self.total_dim}")

        # Override init_ps_values to include multipliers
        self.init_ps_values = self._generate_ps_values_with_multipliers()
    
    def decode_mu(self, mu_full):
        """Convert full multiplier trajectory to ps_values format."""
        mu_interior = mu_full[1:-1, :]  # [p-1, n_multipliers]
        mu_ps_values = mu_interior.T.flatten().reshape(-1, 1)
        return mu_ps_values
    
    def _generate_ps_values_with_multipliers(self):
        """Initialize states and multipliers"""
        if self.IC_type is None:
            base_ps_values = self.generate_ps_traj_line()
        elif self.IC_type == 'low_acc':
            base_ps_values = self.generate_ps_traj_min_accel_v2()
        elif self.IC_type == "low_acc_constrained":
            base_ps_values = self.generate_ps_traj_min_accel_v3(self.min_acc_val)
        elif self.IC_type == "straight_line_no_manifold":
            base_ps_values = self.generate_ps_traj_line_no_manifold()
        else:
            raise ValueError(f"IC_type: {self.IC_type} not recognized")
        
        # Initialize multipliers
        if self.mu_warm_start is not None:
            # Use provided warm start
            if self.mu_warm_start.shape != (self.n_state_constraints, self.p):
                raise ValueError(f"mu_warm_start shape {self.mu_warm_start.shape} "
                               f"doesn't match expected {(self.n_state_constraints, self.p)}")
            mu_ps_matrix = self.mu_warm_start.copy()
            print(f"Using warm start multipliers with shape {mu_ps_matrix.shape}")
        else:
            # Cold start - small random positive values
            np.random.seed(42)  # For reproducibility
            mu_ps_matrix = 0.0 * np.random.rand(self.p + 1, self.n_state_constraints)
            print(f"Cold start: initialized {self.n_state_constraints} multipliers")
        # Use decode to convert to ps_values format (same as states)
        mu_ps_values = self.decode_mu(mu_ps_matrix)
        print(f"Multiplier ps_values shape: {mu_ps_values.shape}")

        # Combine states and multipliers
        combined_ps_values = np.vstack([base_ps_values, mu_ps_values])

        print(f"Total ps_values shape: {combined_ps_values.shape}")
        print(f"  - States: {base_ps_values.shape}")
        print(f"  - Multipliers: {mu_ps_values.shape}")
        
        return combined_ps_values
    
    def get_dimensions(self):
        """Return dimension information for easy access"""
        return {
            'n_states': self.n_states,
            'n_multipliers': self.n_state_constraints,
            'total_dim': self.total_dim,
            'p': self.p,
            'N': self.N
        }
    
    def extract_states_and_multipliers(self, ps_values):
        """Extract state and multiplier components from ps_values"""
        if ps_values.shape[0] != self.total_dim:
            raise ValueError(f"ps_values shape {ps_values.shape} doesn't match total_dim {self.total_dim}")
        
        states = ps_values[:self.n_states, :]      # First 4 rows (states)
        multipliers = ps_values[self.n_states:, :] # Last 8 rows (multipliers)
        
        return states, multipliers
    
    def extract_final_multipliers(self, solution_matrix):
        """Extract final multiplier values from solution for warm start"""
        final_solution = solution_matrix[-1, :]  # Last time point
        mu_final = final_solution[self.n_states:].reshape(self.n_state_constraints, -1)
        mu_warm = np.tile(mu_final, (1, self.p))
        return mu_warm
    
    def create_warm_start_copy(self, previous_result, new_name_suffix="_warm"):
        """Create a new parameter set with warm start from previous solution"""
        mu_warm = self.extract_final_multipliers(previous_result.sol)
        
        return ParameterSetActivatedStateLimitsALM(
            p=self.p, N=self.N, X0=self.X0, Xf=self.Xf, 
            name=self.name + new_name_suffix,
            s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, 
            method_name=self.method_name, max_steps=self.max_steps, ns_points=self.ns_points,
            j_type=self.j_type, fp_urdf=self.fp_urdf,
            c_cons=self.c_cons, k_cons=self.k_cons, 
            state_lower=self.state_lower, state_upper=self.state_upper,
            mu_warm_start=mu_warm, IC_type=self.IC_type, q_traj=self.q_traj, 
            scenario_name=self.scenario_name
        )
    
    def __str__(self):
        return "ParameterSetActivatedStateLimitsALM"

class ParameterSetActivatedObstaclesALM(ParameterSetBase):
    """
    Parameter set for Augmented Lagrangian Method with obstacle constraints.
    Extends ParameterSetBase to include multiplier initialization and warm start for sphere obstacles.
    """
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps,
                 ns_points, j_type, fp_urdf, c_cons, k_cons, obstacles_info, 
                 mu_warm_start=None, IC_type=None, q_traj=None, scenario_name=None):
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                        max_steps, ns_points, j_type, fp_urdf, IC_type=IC_type, 
                        q_traj=q_traj, scenario_name=scenario_name)
        # ALM-specific parameters
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.obstacles = obstacles_info  # [num_obstacles × 4] array
        self.mu_warm_start = mu_warm_start

        self.num_obstacles = obstacles_info.shape[0]
        self.num_active_frames = N  # For double pendulum: 2 joints
        self.n_obstacle_constraints = self.num_active_frames * self.num_obstacles  # e.g., 2 * 1 = 2
        self.n_states = 2 * N  # Position + velocity for each joint
        self.total_dim = self.n_states + self.n_obstacle_constraints

        print(f"Obstacle constraints setup:")
        print(f"  - Number of obstacles: {self.num_obstacles}")
        print(f"  - Number of active frames: {self.num_active_frames}")
        print(f"  - Total obstacle constraints: {self.n_obstacle_constraints}")
        print(f"  - State dimensions: {self.n_states}")
        print(f"  - Total dimensions: {self.total_dim}")

        # Override init_ps_values to include multipliers
        self.init_ps_values = self._generate_ps_values_with_multipliers()
    def decode_mu(self, mu_full):
        """
        Convert full multiplier trajectory to ps_values format.
        Same pattern as decode() but for multipliers.
        
        Args:
            mu_full: np.ndarray: [p+1, n_multipliers] full multiplier trajectory
        
        Returns:
            mu_ps_values: np.ndarray: [(p-1)*n_multipliers, 1] ps_values format
        """
        # Remove boundary rows (first and last), same as decode does
        mu_interior = mu_full[1:-1, :]  # [p-1, n_multipliers]
        mu_ps_values = mu_interior.T.flatten().reshape(-1, 1)
        return mu_ps_values
    def _generate_ps_values_with_multipliers(self):
        """Initialize states and multipliers"""
        # Get base state trajectory from parent class methods
        if self.IC_type is None:
            base_ps_values = self.generate_ps_traj_line()#<-tests being done with this thing
        elif self.IC_type == 'low_acc':
            base_ps_values = self.generate_ps_traj_min_accel_v2()
        elif self.IC_type == "low_acc_constrained":
            base_ps_values = self.generate_ps_traj_min_accel_v3(self.min_acc_val)
        elif self.IC_type == "straight_line_no_manifold":
            base_ps_values = self.generate_ps_traj_line_no_manifold()
        else:
            raise ValueError(f"IC_type: {self.IC_type} not recognized")
        # Initialize multipliers
        if self.mu_warm_start is not None:
            # Use provided warm start, if doing Phase 1- Phase 2
            if self.mu_warm_start.shape != (self.n_obstacle_constraints, self.p):
                raise ValueError(f"mu_warm_start shape {self.mu_warm_start.shape} "
                               f"doesn't match expected {(self.n_obstacle_constraints, self.p)}")
            mu_ps_matrix = self.mu_warm_start.copy()
            print(f"Using warm start multipliers with shape {mu_ps_matrix.shape}")
        else:
            # Cold start - small random positive values, or just zeroes
            np.random.seed(42)  # For reproducibility
            mu_ps_matrix = 0.0 * np.random.rand(self.p + 1, self.n_obstacle_constraints)
            print(f"Cold start: initialized {self.n_obstacle_constraints} multipliers")
        # Use decode to convert to ps_values format (same as states)
        mu_ps_values = self.decode_mu(mu_ps_matrix)
        print(f"Multiplier ps_values shape: {mu_ps_values.shape}")

        # Combine states and multipliers
        combined_ps_values = np.vstack([base_ps_values, mu_ps_values])

        print(f"Total ps_values shape: {combined_ps_values.shape}")
        print(f"  - States: {base_ps_values.shape}")
        print(f"  - Multipliers: {mu_ps_values.shape}")
        return combined_ps_values
    
    def get_dimensions(self):
        """Return dimension information for easy access"""
        return {
            'n_states': self.n_states,
            'n_multipliers': self.n_obstacle_constraints,
            'total_dim': self.total_dim,
            'p': self.p,
            'N': self.N,
            'num_obstacles': self.num_obstacles,
            'num_active_frames': self.num_active_frames
        }
    
    def extract_states_and_multipliers(self, ps_values):
        """Extract state and multiplier components from ps_values"""
        if ps_values.shape[0] != self.total_dim:
            raise ValueError(f"ps_values shape {ps_values.shape} doesn't match total_dim {self.total_dim}")
        
        states = ps_values[:self.n_states, :]      # First 2*N rows
        multipliers = ps_values[self.n_states:, :] # Last n_obstacle_constraints rows
        
        return states, multipliers
    
    def extract_final_multipliers(self, solution_matrix):
        """Extract final multiplier values from solution for warm start"""
        # Solution matrix shape: [ns_points, total_dim]
        # Final multipliers are in the last n_obstacle_constraints rows of the final solution
        final_solution = solution_matrix[-1, :]  # Last time point
        mu_final = final_solution[self.n_states:].reshape(self.n_obstacle_constraints, -1)
        mu_warm = np.tile(mu_final, (1, self.p))
        return mu_warm
    
    def create_warm_start_copy(self, previous_result, new_name_suffix="_warm"):
        """Create a new parameter set with warm start from previous solution"""
        mu_warm = self.extract_final_multipliers(previous_result.sol)
        
        return ParameterSetActivatedObstaclesALM(
            p=self.p, N=self.N, X0=self.X0, Xf=self.Xf, 
            name=self.name + new_name_suffix,
            s_max=self.s_max, k=self.k, abs_tol=self.abs_tol, rel_tol=self.rel_tol, 
            method_name=self.method_name, max_steps=self.max_steps, ns_points=self.ns_points,
            j_type=self.j_type, fp_urdf=self.fp_urdf,
            c_cons=self.c_cons, k_cons=self.k_cons, obstacles_info=self.obstacles_info,
            mu_warm_start=mu_warm, IC_type=self.IC_type, q_traj=self.q_traj, 
            scenario_name=self.scenario_name
        )
    
    def __str__(self):
        return "ParameterSetActivatedObstaclesALM"
    





class ParameterSetActivatedSimpleSphere(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, c_cons, k_cons, obs_mat, scenario_name, q_traj=None):
        """
        Initializes the ParameterSetActivatedSimpleSphere class for trajectory generation problems with sphere obstacle avoidance constraints.

        Args:
            - p (int): Degree of the polynomial.
            - N (int): Number of bodies.
            - X0 (np.ndarray): Initial state vector (2*N, 1).
            - Xf (np.ndarray): Final state vector (2*N, 1).
            - name (str): Name of the parameter set.
            - s_max (float): Maximum arc length.
            - k (int): Penalty parameter.
            - abs_tol (float): Absolute tolerance for the ODE solver.
            - rel_tol (float): Relative tolerance for the ODE solver.
            - method_name (str): Name of the ODE solver method.
            - max_steps (int): Maximum number of steps for the ODE solver.
            - ns_points (int): Number of sample points.
            - j_type (np.ndarray): Joint type array (2*N, 1).
            - fp_urdf (str): File path to the URDF file.
            - c_cons (float): Constraint activation function coefficient controlling how sharply the penalty activates upon constraint violation.
            - k_cons (float): Constraint penalty parameter.
            - obs_mat (np.ndarray): Obstacle matrix (num_obstacles, 4) where each row is [x, y, z, r] (center and radius of the sphere).
            - scenario_name (str): Name of the scenario.
            - q_traj (np.ndarray, optional): Trajectory matrix. Default is None.

        Returns:
            - None
        """
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                         max_steps, ns_points, j_type, fp_urdf, q_traj=q_traj)
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.obs_mat = obs_mat
        self.scenario_name = scenario_name
    
    def __str__(self):
        return "ParameterSetActivatedSimpleSphere"
    

class ParameterSetActivated(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, cons_flag, scenario_name,
                 min_acc_val=None, IC_type=None,
                 c_cons_obs=None, k_cons_obs=None, obs_mat=None, 
                 c_cons_state=None, k_cons_state=None, x_lower_state=None, x_upper_state=None,
                 c_cons_input=None, k_cons_input=None, u_lower_input=None, u_upper_input=None, 
                 c_cons_input_endpoint=None, k_cons_input_endpoint=None, u_lower_input_endpoint=None, u_upper_input_endpoint=None,
                 c_cons_contact=None, k_cons_contact=None, 
                 k_cons_traj_tracking=None,
                 time_scaling_factor=1.0,
                 q_traj=None,
                 boxes=None,
                 k_cons_box=None,
                 c_cons_box=None,
                 joint_spheres=None,
                 c_cons_accel_endpoint=None, k_cons_accel_endpoint=None, a_lower_accel_endpoint=None, a_upper_accel_endpoint=None):
        """
        Initializes the ParameterSetActivatedSimpleSphere class for trajectory generation problems with sphere obstacle avoidance constraints.

        Args:
            - p (int): Degree of the polynomial.
            - N (int): Number of bodies.
            - X0 (np.ndarray): Initial state vector (2*N, 1).
            - Xf (np.ndarray): Final state vector (2*N, 1).
            - name (str): Name of the parameter set.
            - s_max (float): Maximum arc length.
            - k (int): Penalty parameter.
            - abs_tol (float): Absolute tolerance for the ODE solver.
            - rel_tol (float): Relative tolerance for the ODE solver.
            - method_name (str): Name of the ODE solver method.
            - max_steps (int): Maximum number of steps for the ODE solver.
            - ns_points (int): Number of sample points.
            - j_type (np.ndarray): Joint type array (2*N, 1).
            - fp_urdf (str): File path to the URDF file.
            - cons_flag (np.ndarray): an array of shape (6,) that contain 0s and 1s, to 
                indicate the type of constraints that is taking into consideration, 1 = 
                True, 0 = False. [obs, state_limit, input, input_endpoint, contact, trajectory_tracking, box_obs, accel_endpoint]
            - c_cons (float): Constraint activation function coefficient controlling how sharply the penalty activates upon constraint violation.
            - k_cons (float): Constraint penalty parameter.
            - obs_mat (np.ndarray): Obstacle matrix (num_obstacles, 4) where each row is [x, y, z, r] (center and radius of the sphere).
            - scenario_name (str): Name of the scenario.
            - q_traj (np.ndarray, optional): Trajectory matrix. Default is None.

        Returns:
            - None
        """
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                         max_steps, ns_points, j_type, fp_urdf, q_traj=q_traj,
                         min_acc_val=min_acc_val, IC_type=IC_type)
        if len(cons_flag) != 8:
            print(f"cons_flag has wrong size = {len(cons_flag)}.")
            exit(1)
                
        self.cons_flag = cons_flag
        self.c_cons_obs = c_cons_obs
        self.k_cons_obs = k_cons_obs
        self.obs_mat = copy.deepcopy(obs_mat)
        self.scenario_name = scenario_name
        self.c_cons_state = c_cons_state
        self.k_cons_state = k_cons_state
        self.x_lower_state = x_lower_state
        self.x_upper_state = x_upper_state
        self.c_cons_input = c_cons_input
        self.k_cons_input = k_cons_input
        self.u_lower_input = u_lower_input
        self.u_upper_input = u_upper_input
        self.c_cons_input_endpoint = c_cons_input_endpoint
        self.k_cons_input_endpoint = k_cons_input_endpoint
        self.u_lower_input_endpoint = u_lower_input_endpoint
        self.u_upper_input_endpoint = u_upper_input_endpoint
        self.c_cons_contact = c_cons_contact
        self.k_cons_contact = k_cons_contact
        self.k_cons_traj_tracking = k_cons_traj_tracking
        self.time_scaling_factor = time_scaling_factor
        self.boxes = boxes
        self.k_cons_box = k_cons_box
        self.c_cons_box = c_cons_box
        self.joint_spheres = joint_spheres
        
        if (self.joint_spheres is not None) and (self.obs_mat is not None):
            self.obs_mat[:, 3] += max(joint_spheres)
        self.c_cons_accel_endpoint = c_cons_accel_endpoint
        self.k_cons_accel_endpoint = k_cons_accel_endpoint
        self.a_lower_accel_endpoint = a_lower_accel_endpoint
        self.a_upper_accel_endpoint = a_upper_accel_endpoint
    
    def __str__(self):
        return "ParameterSetActivated"
    
    def get_semi_unique_identifier(self):
        """Generate a unique identifier based on specific parameter values."""
        params = [
            self.s_max, self.k, self.abs_tol, self.rel_tol, self.p, self.N,
            self.X0.flatten().tolist(), self.Xf.flatten().tolist(),
            self.scenario_name, self.c_cons_obs, self.k_cons_obs,
            self.c_cons_state, self.k_cons_state, self.c_cons_input, self.k_cons_input,
            self.k_cons_box, self.c_cons_box
        ]
        
        # Convert to string representation, ensuring reproducibility
        params_str = str(params)
        
        # Generate a hash
        unique_id = hashlib.md5(params_str.encode()).hexdigest()
        
        return unique_id


def generate_parameter_sets(p_v, s_max_v, k_v, abs_tol_v, rel_tol_v, run_name, method_name, 
                            max_steps, ns_points, N, j_type, fp_urdf, X0, Xf, 
                            class_cons=ParameterSetBase, IC_type = None, x_max_lower=None, 
                            x_max_upper=None, u_max_lower=None, u_max_upper=None, u_max_lower_endpoint=None, u_max_upper_endpoint=None, c_cons_v=None, k_cons_v=None, obs_mat=None, 
                            q_traj=None, scenario_name=None, time_scaling_factor_v=None, min_acc_val=None,
                            boxes=None, joint_spheres=None):
    
    """
    Generates a list of parameter sets for trajectory generation problems, including those with state constraints and sphere obstacle avoidance constraints.

    Args:
        - p_v (list of int): List of degrees of the polynomial.
        - s_max_v (list of float): List of maximum arc lengths.
        - k_v (list of int): List of penalty parameters.
        - abs_tol_v (list of float): List of absolute tolerances for the ODE solver.
        - rel_tol_v (list of float): List of relative tolerances for the ODE solver.
        - run_name (str): Name of the run.
        - method_name (str): Name of the ODE solver method.
        - max_steps (int): Maximum number of steps for the ODE solver.
        - ns_points (int): Number of sample points.
        - N (int): Number of bodies.
        - j_type (np.ndarray): Joint type array (2*N, 1).
        - fp_urdf (str): File path to the URDF file.
        - X0 (np.ndarray): Initial state vector (2*N, 1).
        - Xf (np.ndarray): Final state vector (2*N, 1).
        - class_cons (type): Class constructor for the parameter set. Default is ParameterSetBase.
        - IC_type (str, optional): Initial condition type. Default is None.
        - x_max_lower (np.ndarray, optional): Lower bounds for the state constraints. Default is None.
        - x_max_upper (np.ndarray, optional): Upper bounds for the state constraints. Default is None.
        - c_cons_v (list of float, optional): List of constraint activation function coefficients. Default is None.
        - k_cons_v (list of float, optional): List of constraint penalty parameters. Default is None.
        - obs_mat (np.ndarray, optional): Obstacle matrix (4, num_obstacles) where each column is [x, y, z, r] (center and radius of the sphere). Default is None.
        - q_traj (np.ndarray, optional): Trajectory matrix. Default is None.
        - scenario_name (str, optional): Name of the scenario. Default is None.
        - boxes: instance of ps_aghf.Boxes

    Returns:
        - list: A list of parameter set instances.
    """

    parameter_sets = []

    if class_cons  == ParameterSetBase:
        for p, s_max, k, abs_tol, rel_tol in product(p_v, s_max_v, k_v, abs_tol_v, rel_tol_v):
            curr_param_set = class_cons(name=run_name, p=p, s_max=s_max, k=k, abs_tol=abs_tol, 
                                        rel_tol=rel_tol, method_name=method_name, 
                                        max_steps=max_steps, ns_points=ns_points, N=N, j_type=j_type, 
                                        fp_urdf=fp_urdf, X0=X0, Xf=Xf, IC_type = IC_type, 
                                        q_traj=q_traj, scenario_name=scenario_name)
            parameter_sets.append(curr_param_set)
    elif class_cons in [ParameterSetActivatedState, ParameterSetActivatedSimpleSphere]:
        if (type(k_cons_v) == list) and ( type(c_cons_v) == list):
            for p, s_max, k, abs_tol, rel_tol, k_cons, c_cons in product(p_v, s_max_v, k_v, 
                                                                         abs_tol_v, rel_tol_v, 
                                                                         k_cons_v, c_cons_v):
                if k_cons is None:
                    k_cons = k

                if class_cons == ParameterSetActivatedState:
                    curr_param_set = class_cons(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, 
                                                k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                                method_name=method_name, max_steps=max_steps,
                                                ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, 
                                                c_cons=c_cons, k_cons=k_cons, x_lower=x_max_lower, 
                                                x_upper=x_max_upper, q_traj=q_traj)
                elif class_cons == ParameterSetActivatedSimpleSphere:
                    curr_param_set = class_cons(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, 
                                                k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                                method_name=method_name, max_steps=max_steps,
                                                ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, 
                                                c_cons=c_cons, k_cons=k_cons, obs_mat=obs_mat, 
                                                q_traj=q_traj, scenario_name=scenario_name)
                parameter_sets.append(curr_param_set)
    # TODO: implement input constraints, input constraints endpoint here
    elif class_cons == ParameterSetActivated:
        if (type(k_cons_v) == list) and (type(c_cons_v) == list):

            cons_flag = np.array([0, 0, 0, 0, 0, 0, 0])
            if obs_mat is not None:
                cons_flag[0] = 1
                # we assume that the transpose is done outside
                # here he will just check that obs_mat has the correct dimensions
                # expected by c++
                if obs_mat.shape[1] != 4:
                    raise("Error in obs_mat dimension!")
                # ipdb.set_trace()
                # obs_mat = obs_mat.T.reshape(-1,4) # need to reformat the obs_mat so that the obs_mat in C++ works correctly
            if (x_max_lower is not None) and (x_max_upper is not None):
                cons_flag[1] = 1
            if (u_max_lower is not None) and (u_max_upper is not None):
                cons_flag[2] = 1
            if (k_cons_v[0][3] is not None): # end point input constraints
                cons_flag[3] = 1
            if (k_cons_v[0][4] is not None): # contact penalty
                cons_flag[4] = 1
            if (k_cons_v[0][5] is not None): # trajectory penalty
                cons_flag[5] = 1
            if (k_cons_v[0][6] is not None): # box obstacle penalty
                cons_flag[6] = 1

            
            # ipdb.set_trace()            
            for p, s_max, k, abs_tol, rel_tol, k_cons, c_cons, t_scaling_factor in product(p_v, s_max_v, k_v, # here k_cons should be list of size 5, c_cons a list of size 4 
                                                                         abs_tol_v, rel_tol_v, # [k_cons_obs, k_cons_state, k_cons_input], [c_cons_obs, c_cons_state, c_cons_input]
                                                                         k_cons_v, c_cons_v, time_scaling_factor_v):
                if k_cons is None:
                    k_cons = [k, k, k, k, k, k]
                '''
                def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, cons_flag, scenario_name,
                 c_cons_obs=None, k_cons_obs=None, obs_mat=None, 
                 c_cons_state=None, k_cons_state=None, x_lower_state=None, x_upper_state=None,
                 c_cons_input=None, k_cons_input=None, u_lower_input=None, u_upper_input=None, q_traj=None):
                '''
                # breakpoint()
                curr_param_set = class_cons(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, 
                                            k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                            method_name=method_name, max_steps=max_steps,
                                            ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, 
                                            cons_flag=cons_flag, scenario_name=scenario_name, 
                                            c_cons_obs=c_cons[0], k_cons_obs=k_cons[0], obs_mat=obs_mat, 
                                            c_cons_state=c_cons[1], k_cons_state=k_cons[1], 
                                            x_lower_state=x_max_lower, x_upper_state=x_max_upper,
                                            c_cons_input=c_cons[2], k_cons_input=k_cons[2], 
                                            u_lower_input=u_max_lower, u_upper_input=u_max_upper,
                                            c_cons_input_endpoint=c_cons[3], k_cons_input_endpoint=k_cons[3], 
                                            u_lower_input_endpoint=u_max_lower_endpoint, 
                                            u_upper_input_endpoint=u_max_upper_endpoint,
                                            c_cons_contact=c_cons[4], k_cons_contact=k_cons[4],
                                            k_cons_traj_tracking=k_cons[5],
                                            q_traj=q_traj, time_scaling_factor=t_scaling_factor,
                                            min_acc_val=min_acc_val, IC_type=IC_type,
                                            boxes=boxes,
                                            k_cons_box=k_cons[6], c_cons_box=c_cons[6],
                                            joint_spheres=joint_spheres)
                                            
                parameter_sets.append(curr_param_set)
    elif class_cons == ParameterSetActivatedInputALM:
        if (type(k_cons_v) == list) and (type(c_cons_v) == list):
            for p, s_max, k, abs_tol, rel_tol, k_cons, c_cons in product(p_v, s_max_v, k_v, 
                                                                         abs_tol_v, rel_tol_v, 
                                                                         k_cons_v, c_cons_v):
                if k_cons is None:
                    k_cons=k
                curr_param_set = class_cons(
                    p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, 
                    k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                    method_name=method_name, max_steps=max_steps,
                    ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, 
                    c_cons=c_cons, k_cons=k_cons, 
                    u_lower=u_max_lower, u_upper=u_max_upper,
                    IC_type=IC_type, q_traj=q_traj, scenario_name=scenario_name
                )
                parameter_sets.append(curr_param_set)


    else:
        raise("Class: ", class_cons, " is not supported")
    
    
    return parameter_sets