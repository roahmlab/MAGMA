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
    else:
        raise("Class: ", class_cons, " is not supported")
    
    return parameter_sets