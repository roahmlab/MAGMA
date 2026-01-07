from .cheb import Cheb
from .parameter_set import ParameterSetBase
from .parameter_set import ParameterSetActivatedState
from .parameter_set import ParameterSetActivatedSimpleSphere
from .parameter_set import ParameterSetActivatedInput
from .parameter_set import ParameterSetActivatedInputEndpoint
from .parameter_set import ParameterSetState
from .parameter_set import ParameterSetPositionTracking
from .parameter_set import ParameterSetActivated
from .parameter_set import ParameterSetActivatedInputALM
from .parameter_set import ParameterSetActivatedObstaclesALM
from .parameter_set import ParameterSetActivatedStateLimitsALM
from .parameter_set import ParameterSetActivatedCompositeALM

from .utils import load_from_pickle
import aghf_pybind
from .result import ResultBase
from .control_extraction import compute_u_matrix_static
from .control_extraction import compute_u_sq_doubleint
from .control_extraction import compute_u_sq_spiral
#from .aghf import ALMConstraintBuilder  # Import your builder
import ipdb
import numpy as np
import pinocchio as pin
import scipy.integrate as integrate
import copy
from ps_aghf.boxes import Boxes
from numpy.testing import assert_allclose


import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend for server
import matplotlib.pyplot as plt
import numpy as np
from collections import defaultdict
import os

class SimpleTracker:
    def __init__(self, save_dir='optimization_plots'):
        self.save_dir = save_dir
        os.makedirs(save_dir, exist_ok=True)
        self.iteration = 0
        
    def plot_states(self, dXi_e_ds):
        """Plot all 4 states across 6 timesteps"""
        fig, axes = plt.subplots(2, 2, figsize=(12, 8))
        axes = axes.flatten()  # Make indexing easier
        
        timesteps = range(6)  # 0 to 5
        
        for state_idx in range(4):  # 4 states
            ax = axes[state_idx]
            values = dXi_e_ds[:, state_idx]  # Extract column for this state
            
            ax.plot(timesteps, values, 'o-', linewidth=2, markersize=6)
            ax.set_title(f'State {state_idx+1} Derivatives')
            ax.set_xlabel('Timestep')
            ax.set_ylabel(f'dXi_e_ds[:,{state_idx}]')
            ax.grid(True)
            
            # Add value labels on points
            for t, val in enumerate(values):
                ax.annotate(f'{val:.2e}', (t, val), 
                           textcoords="offset points", xytext=(0,10), ha='center')
        
        plt.suptitle(f'State Derivatives at Iteration {self.iteration}')
        plt.tight_layout()
        plt.savefig(f'{self.save_dir}/states_iteration_{self.iteration:04d}.png', dpi=150)
        plt.close()
        
        self.iteration += 1

class SimpleLogger:
    def __init__(self, save_dir='optimization_logs'):
        self.save_dir = save_dir
        os.makedirs(save_dir, exist_ok=True)
        self.iteration = 0
        
        # Open file for writing (will overwrite if exists)
        self.logfile = open(f'{self.save_dir}/derivatives_log.txt', 'w')
        
        # Write header
        self.logfile.write("# Optimization derivatives log\n")
        self.logfile.write("# Format: Iteration, ||dXi_e_ds||, max|dXi_e_ds|, ||dmu_e_ds||, max|dmu_e_ds|\n")
        self.logfile.write("# Then 6 rows of dXi_e_ds (6 timesteps x 4 states)\n")
        self.logfile.write("# Then 6 rows of dmu_e_ds (6 timesteps x 14 multipliers)\n")
        self.logfile.write("#" + "="*80 + "\n")
        self.logfile.flush()  # Ensure header is written immediately
        
    def log_derivatives(self, dXi_e_ds, dmu_e_ds):
        """Log derivative values to text file"""
        self.iteration += 1
        
        # Calculate summary statistics
        dXi_norm = np.linalg.norm(dXi_e_ds)
        dXi_max = np.max(np.abs(dXi_e_ds))
        dmu_norm = np.linalg.norm(dmu_e_ds)
        dmu_max = np.max(np.abs(dmu_e_ds))
        
        # Write iteration header with summary
        self.logfile.write(f"\nIteration {self.iteration:6d}: ")
        self.logfile.write(f"||dXi||={dXi_norm:.3e}, max|dXi|={dXi_max:.3e}, ")
        self.logfile.write(f"||dmu||={dmu_norm:.3e}, max|dmu|={dmu_max:.3e}\n")
        
        # Write dXi_e_ds matrix (6x4)
        self.logfile.write("dXi_e_ds:\n")
        for row in dXi_e_ds:
            self.logfile.write("  " + " ".join(f"{val:12.5e}" for val in row) + "\n")
        
        # Write dmu_e_ds matrix (6x14) 
        self.logfile.write("dmu_e_ds:\n")
        for row in dmu_e_ds:
            self.logfile.write("  " + " ".join(f"{val:12.5e}" for val in row) + "\n")
        
        # Flush every few iterations to ensure data is saved
        
        self.logfile.flush()
            
        # Optional: print progress to console occasionally
        if self.iteration % 100 == 0:
            print(f"Logged iteration {self.iteration}: ||dXi||={dXi_norm:.2e}, ||dmu||={dmu_norm:.2e}")
    
    def close(self):
        """Close the log file"""
        if self.logfile:
            self.logfile.close()
    
    def __del__(self):
        """Ensure file is closed when object is deleted"""
        self.close()



class ALMConstraintBuilder:
    "tiny helper class to build constraints that feed into c++ backend for unit-tests"

    def __init__ (self, fp_urdf, k, j_type, D, D2, scaling=1.0, use_jacobian=True):
        self.fp_urdf = fp_urdf
        self.k = k  
        self.j_type = j_type
        self.D = D
        self.D2 = D2
        self.scaling = scaling
        self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type,
                                                              self.D, self.D2, scaling_val=self.scaling, use_jacobian=use_jacobian)
        self.constraints = []
        self.total_constraints = 0

    def add_input_constraints(self, u_lower, u_upper, c_cons=100, k_cons=100):
        """Add input torque constraints"""
        constraint = {
            "type": "input",
            "u_lower": np.array(u_lower).reshape(-1, 1).astype(dtype=np.double, order='F'),
            "u_upper": np.array(u_upper).reshape(-1, 1).astype(dtype=np.double, order='F'),
            "c_cons": c_cons,
            "k_cons": k_cons
        }
        self.constraints.append(constraint)
        self.total_constraints += 2 * len(u_lower)  # 2 bounds per joint, can also use u_upper here
        print(f"Added input constraints: {len(u_lower)} joints, {2 * len(u_lower)} constraints")
        return self
    
    def add_obstacle_constraints(self, obstacles_info, c_cons=1000, k_cons=100):
        """Add SPHERICAL obstacle constraints"""
        obstacles_array = np.array(obstacles_info).astype(dtype=np.double, order='F')

        if obstacles_array.ndim == 1:
            obstacles_array = obstacles_array.reshape(1, -1)

        constraint = {
            "type": "obstacles", 
            "obstacles_info": obstacles_array,
            "c_cons": c_cons,
            "k_cons": k_cons
        }

        self.constraints.append(constraint)
        #Double pend in Pinochhio has two joint frames
        self.total_constraints += 2 * obstacles_array.shape[0]
        print(f"Added obstacle constraints: {obstacles_array.shape[0]} obstacles, {2 * obstacles_array.shape[0]} constraints")
        return self
    
    def add_state_constraints(self, x_lower, x_upper, c_cons=1000, k_cons=100):
        """Add state limit constraints"""  
        constraint = {
            "type": "state",
            "x_lower": np.array(x_lower).reshape(-1, 1).astype(dtype=np.double, order='F'),
            "x_upper": np.array(x_upper).reshape(-1, 1).astype(dtype=np.double, order='F'),
            "c_cons": c_cons,
            "k_cons": k_cons
        }
        self.constraints.append(constraint)
        self.total_constraints += 2 * len(x_lower)  # 2 bounds per state
        print(f"Added state constraints: {len(x_lower)} states, {2 * len(x_lower)} constraints")
        return self
    
    def add_DF_constraint(self,k_cons):
        constraint = {
            "type": "DF",
            "k_cons":k_cons
        }
        self.constraints.append(constraint)
        self.total_constraints += 2 #Hardcode...for now
        return self
    
    def build(self):
        """Build the composite constraint system"""
        if not self.constraints:
            raise ValueError("No constraints added! Use add_*_constraints() methods first.")
        
        print(f"\nBuilding composite ALM with {len(self.constraints)} constraint types, {self.total_constraints} total constraints")
        # Create the composite system
        self.aghf_wrapper.create_composite_ALM_constraints()
        
        # Add each constraint type
        # for constraint in self.constraints:
        #     if constraint["type"] == "input":
        #         self.aghf_wrapper.add_input_constraints_to_composite(
        #             constraint["u_lower"], constraint["u_upper"],
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     elif constraint["type"] == "state":
        #         self.aghf_wrapper.add_state_constraints_to_composite(
        #             constraint["x_lower"], constraint["x_upper"], 
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     elif constraint["type"] == "obstacles":
        #         self.aghf_wrapper.add_obstacle_constraints_to_composite(
        #             constraint["obstacles_info"],
        #             constraint["c_cons"], constraint["k_cons"]
        #         )

        # for constraint in self.constraints:
        #     if constraint["type"] == "state":
        #         self.aghf_wrapper.add_state_constraints_to_composite(
        #             constraint["x_lower"], constraint["x_upper"], 
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     elif constraint["type"] == "input":
        #         self.aghf_wrapper.add_input_constraints_to_composite(
        #             constraint["u_lower"], constraint["u_upper"],
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     elif constraint["type"] == "obstacles":
        #         self.aghf_wrapper.add_obstacle_constraints_to_composite(
        #             constraint["obstacles_info"],
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        for constraint in self.constraints:
            if constraint["type"] == "obstacles":
                self.aghf_wrapper.add_obstacle_constraints_to_composite(
                    constraint["obstacles_info"],
                    constraint["c_cons"], constraint["k_cons"]
                )
            elif constraint["type"] == "input":
                self.aghf_wrapper.add_input_constraints_to_composite(
                    constraint["u_lower"], constraint["u_upper"],
                    constraint["c_cons"], constraint["k_cons"]
                )
            elif constraint["type"] == "state":
                self.aghf_wrapper.add_state_constraints_to_composite(
                    constraint["x_lower"], constraint["x_upper"], 
                    constraint["c_cons"], constraint["k_cons"]
                )
            elif constraint["type"] == "DF":
                self.aghf_wrapper.add_dynamic_feasibility_constraints_to_composite(
                constraint["k_cons"])

        # Verify the constraint count
        actual_count = self.aghf_wrapper.get_composite_constraint_count()
        if actual_count != self.total_constraints:
            print(f"Warning: Expected {self.total_constraints} constraints, got {actual_count}")

        print(f"Composite ALM built successfully with {actual_count} constraints")
        return self.constraints, actual_count




class Aghf(Cheb):
    def __init__(self, pset, print_debug=False, log_fn="log.txt", abs_tol_lagr=1e-10, 
                 rel_tol_lagr=1e-10, mode="general", use_jacobian=True, scaling=1.0):
        """
        Args:
            - pset (ParameterSetBase): instance of ParameterSetBase
            - print_debug (bool): True means to print debugging information and compute the lagrangian
            - log_fn (str): which log file to print the output of the print statement
            - abs_tol_lagr (float): absolute tolerance in the integration of the lagrangian
            - rel_tol_lagr (float): relative tolerance in the integration of the lagrangian
            - mode (str): "general" or in ["doubleint", "doubleint_vel_cons"]
            - use_jacobian (bool): whether to use the jacobian in the computation of the rhs_pde
            - scaling: double: scaling factor for time
            - pset_ph1 (ParameterSetBase): parameter set for phase 1, if None then pset_ph1 is set to pset
        """

        super().__init__(p=pset.p, N=pset.N, X0=pset.X0, Xf=pset.Xf)
        
        # if pset_ph1 is None:
        #     pset_ph1 = copy.deepcopy(pset)
        
        # # Verify that pset_ph1 and pset are consistent
        # if (pset_ph1.p != pset.p) or (pset_ph1.N != pset.N) or (not np.array_equal(pset_ph1.X0, pset.X0)) or (not np.array_equal(pset_ph1.Xf, pset.Xf)):
        #     raise ValueError("pset_ph1 and pset are not consistent(difference in p or N or X0 or Xf)")
        
        self.model = pin.buildModelFromUrdf(pset.fp_urdf)

        self.dXi_e_ds = np.zeros(shape=(self.p-1, 2*self.N), dtype=np.double, order='F')
        self.J_rhs = np.zeros(shape=( (self.p-1) * 2 * self.N, (self.p-1) * 2 * self.N ), order='F')
        self.pset = pset
        self.print_debug = print_debug
        self.k = pset.k
        self.fp_urdf = pset.fp_urdf
        self.j_type = pset.j_type
        self.mode = mode
        self.scaling= scaling
        self.last_logged_s = None
        open(log_fn, 'w').close()   # nukes the file

        if mode in ["general","phase1","ALM","ALM_phase1"]:
            self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type,
                                                              self.D, self.D2, scaling_val=self.scaling, use_jacobian=use_jacobian)

        if mode in ["ALM", "ALM_phase1"]:
            # self.dmu_e_ds = np.zeros(shape=(self.p-1, 2*self.N), dtype=np.double, order='F')
            # print(f" ALM mode: initialized multiplier storage [{self.p-1} x {2*self.N}]")

            # Get the actual number of multipliers from the parameter set
            if hasattr(pset, 'get_dimensions'):
                n_multipliers = pset.get_dimensions()['n_multipliers']
            else:
                # Fallback to input constraints size
                n_multipliers = 2 * self.N
            
            self.dmu_e_ds = np.zeros(shape=(self.p-1, n_multipliers), dtype=np.double, order='F')
            print(f" ALM mode: initialized multiplier storage [{self.p-1} x {n_multipliers}]")

            print(f"PRAISE BE TO THE OMNISSIAH!")
            if pset.use_interpolation:
                self.use_interpolation = True
                self.n_interpolation = pset.n_interpolation
                self.n_interp_constraints_per_point = pset.n_interp_constraints_per_point
                
                # Pre-allocate interpolation derivative buffer
                self.dmu_interp_ds = np.zeros((self.n_interpolation, self.n_interp_constraints_per_point), 
                                            dtype=np.double, order='F')
                
                # Set interpolation count in C++
                self.aghf_wrapper.set_n_interpolation(self.n_interpolation)
                
                print(f"Interpolation enabled: {self.n_interpolation} points, "
                    f"{self.n_interp_constraints_per_point} constraints per point")
            else:
                self.use_interpolation = False
                self.n_interpolation = 0
                self.n_interp_constraints_per_point = 0
                self.dmu_interp_ds = None

        if hasattr(pset, 'k_cons'):
            # This is the code that will be used with the new formulation of the barrier function
            # b_i(x) = k_cons * g_i(x)^2 * S( g_i( x ) )
            self.k_cons = pset.k_cons

        
            

        if mode in ["general", "phase1"]:
            # This mode is used when solving the OCP for a .urdf
            self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type,
                                                              self.D, self.D2, scaling_val=self.scaling, use_jacobian=use_jacobian)
        if mode in ["spiral", "doubleint", "doubleint_vel_cons"]:
            self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.k, self.N)
        elif mode not in ["general", "phase1", "ALM", "spiral", "doubleint", "doubleint_vel_cons","ALM_phase1"]:
            raise ValueError('''mode has to be "general" or in ["spiral", "doubleint", 
                             "doubleint_vel_cons"].''')

        self.log_fn = log_fn
        self.abs_tol_lagr = abs_tol_lagr
        self.rel_tol_lagr = rel_tol_lagr

        # TODO: this logic has to be modified for the case where we have both state and sphere 
        # obstacle constraints.
        # set up state constraints
        if isinstance(pset, ParameterSetActivatedState):
            print("Setting activated state constraints")
            self.aghf_wrapper.set_activated_state_limits(pset.x_lower, pset.x_upper, pset.c_cons, 
                                                         self.k_cons)
        elif isinstance(pset, ParameterSetActivatedInputALM):
            print("Setting ALM input limit constraints")
            self.aghf_wrapper.set_activated_input_limits_ALM(pset.u_lower, pset.u_upper, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetActivatedObstaclesALM):
            print("Setting ALM spherical obstacle constraints")
            self.aghf_wrapper.set_activated_obstacles_ALM(pset.obstacles, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetActivatedCompositeALM):  # PRIMARY POINT OF ENTRY
            print("Setting ALM composite constraints")
            self._setup_composite_constraints(pset)
        elif isinstance(pset,ParameterSetActivatedStateLimitsALM):
            print("Settinng ALM state constraints")
            self.aghf_wrapper.set_activated_state_limits_ALM(pset.state_lower, pset.state_upper, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetActivatedSimpleSphere):
            print("Setting activated obstacle constraints")
            self.aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetState):
            print("Setting activated state limit constraints")
            self.aghf_wrapper.set_state_limits(pset.x_lower, pset.x_upper, pset.obs_tau)
        elif isinstance(pset, ParameterSetActivatedInput):
            print("Setting activated input limit constraints")
            self.aghf_wrapper.set_activated_input_limits(pset.u_lower, pset.u_upper, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetActivatedInputEndpoint):
            print("Setting activated input limit endpoint constraints")
            self.aghf_wrapper.set_activated_input_limits_endpoint(pset.u_lower, pset.u_upper, pset.c_cons, pset.k_cons)
        elif isinstance(pset, ParameterSetPositionTracking):
            self.aghf_wrapper.set_q_trajectory_penalty(pset.q_traj_ref, self.p-1, pset.k_cons)
        elif isinstance(pset, ParameterSetActivated):
            if pset.cons_flag[0]:
                print("Setting activated sphere obstacle constraints")
                # ipdb.set_trace()
                if (pset.obs_mat is None):
                    raise Exception("Obstacle mat not set for obstacle constraints.")
                # ipdb.set_trace()
                self.aghf_wrapper.set_activated_obstacles(pset.obs_mat.astype(dtype=np.double, order='F'), pset.c_cons_obs, pset.k_cons_obs)
            if pset.cons_flag[1]:
                print("Setting activated state constraints")
                if (pset.x_lower_state is None or pset.x_upper_state is None):
                    raise Exception("State limits not set for state constraints.")
                self.aghf_wrapper.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
            if pset.cons_flag[2]:
                print("Setting activated input constraints")
                if (pset.u_lower_input is None or pset.u_upper_input is None):
                    raise Exception("Input limits not set for input constraints.")
                self.aghf_wrapper.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)
            if pset.cons_flag[3]:
                print("Setting activated input constraints at endpoint")
                if (pset.u_lower_input_endpoint is None or pset.u_upper_input_endpoint is None):
                    raise Exception("Input endpoint limits not set for input endpoint constraints.")
                self.aghf_wrapper.set_activated_input_limits_endpoint(pset.u_lower_input_endpoint, 
                                                                      pset.u_upper_input_endpoint, 
                                                                      pset.c_cons_input_endpoint, 
                                                                      pset.k_cons_input_endpoint)
            if pset.cons_flag[4]:
                print("TBD: Contact Penalty")
            if pset.cons_flag[5]:
                print("TBD: Implement tracking constraints")
            if pset.cons_flag[6]:
                # ipdb.set_trace()
                print("setting activated box obstacles")
                self.aghf_wrapper.set_activated_box_obstacles(
                    pset.boxes.get_cpp_format("obstacle_centers"),
                    pset.boxes.get_cpp_format("obstacle_rotations"),
                    pset.boxes.get_cpp_format("obstacle_dimensions"),
                    pset.joint_spheres,
                    pset.c_cons_boxes,
                    pset.k_cons_boxes
                )
            if pset.cons_flag[7]:
                print("setting activated accel endpoint constraints")
                if (pset.a_lower_accel_endpoint is None or pset.a_upper_accel_endpoint is None):
                    raise Exception("Accel endpoint limits not set for accel endpoint constraints.")
                self.aghf_wrapper.set_activated_accel_limits_endpoint(pset.a_lower_accel_endpoint,
                                                                      pset.a_upper_accel_endpoint,
                                                                      pset.c_cons_accel_endpoint,
                                                                      pset.k_cons_accel_endpoint)

    def _setup_composite_constraints(self, pset):
        """Set up composite constraints using the constraint builder approach"""
        
        
        print(f"Building composite constraints with {len(pset.constraint_list)} constraint types")
        
        # Create constraint builder using the existing wrapper
        # Note: We need to create the composite system on the existing wrapper
        self.aghf_wrapper.create_composite_ALM_constraints()
        
        # Add each constraint type from the parameter set
        # for constraint in pset.constraint_list:
        #     if constraint["type"] == "input":
        #         print(f"  Adding input constraints: c_cons={constraint['c_cons']}, k_cons={constraint['k_cons']}")
        #         self.aghf_wrapper.add_input_constraints_to_composite(
        #             constraint["u_lower"], constraint["u_upper"],
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     elif constraint["type"] == "state":
        #         print(f"  Adding state constraints: c_cons={constraint['c_cons']}, k_cons={constraint['k_cons']}")
        #         self.aghf_wrapper.add_state_constraints_to_composite(
        #             constraint["x_lower"], constraint["x_upper"], 
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     elif constraint["type"] == "obstacles":
        #         print(f"  Adding obstacle constraints: c_cons={constraint['c_cons']}, k_cons={constraint['k_cons']}")
        #         self.aghf_wrapper.add_obstacle_constraints_to_composite(
        #             constraint["obstacles_info"],
        #             constraint["c_cons"], constraint["k_cons"]
        #         )
        #     else:
        #         raise ValueError(f"Unknown constraint type: {constraint['type']}")

        for constraint in pset.constraint_list:
            if constraint["type"] == "state":
                print(f"  Adding state constraints")
                self.aghf_wrapper.add_state_constraints_to_composite(
                    constraint["x_lower"], constraint["x_upper"], 
                    constraint["c_cons_state"], constraint["k_cons_state"]
                )
            elif constraint["type"] == "input":
                print(f"  Adding input constraints")
                self.aghf_wrapper.add_input_constraints_to_composite(
                    constraint["u_lower"], constraint["u_upper"],
                    constraint["c_cons_input"], constraint["k_cons_input"]
                )
            elif constraint["type"] == "obstacles":
                print(f"  Adding obstacle constraints")
                self.aghf_wrapper.add_obstacle_constraints_to_composite(
                    constraint["obstacles_info"],
                    constraint["c_cons_obs"], constraint["k_cons_obs"]
                )
            elif constraint["type"] == "boxes":
                print(f"  Adding box constraints")
                boxes_data = constraint["boxes_data"]
                joint_radii = constraint["joint_radii"]
                # Get box data in C++ format
                box_centers, box_orientations, box_sizes, joint_radii_cpp = \
                    boxes_data.get_box_constraint_format(joint_radii)
                
                self.aghf_wrapper.add_box_constraints_to_composite(
                    box_centers, box_orientations, box_sizes, joint_radii_cpp,
                    constraint["c_cons_boxes"], constraint["k_cons_boxes"]
                )
            elif constraint["type"] == "DF":
                print(f"Adding DFC")
                self.aghf_wrapper.add_dynamic_feasibility_constraints_to_composite(
                constraint["k_cons"])#maybe call this something else?

            else:
                raise ValueError(f"Unknown constraint type: {constraint['type']}")
        
        # Verify the constraint count matches
        actual_count = self.aghf_wrapper.get_composite_constraint_count()
        expected_count = pset.get_dimensions()['n_multipliers']
        
        if actual_count != expected_count:
            raise RuntimeError(f"Constraint count mismatch: expected {expected_count}, got {actual_count}")
        
        print(f" Composite constraints built successfully: {actual_count} total constraints")
    
    def rhs_pde_scikits(self, s, ps_values, d_ps_values_ds_sk):
        """
        This function is intended to be called to debug, specially to compare between the timescaled version with factor one and the un-scaled version.
        This function is called by the scikits ODE solver to compute the right hand side of the PDE.
        Args:
            - s (float): value of how far along we are in the deformation
            - ps_values (np.ndarray): ( (p-1) * 2*N , 1 )
            - d_ps_values_ds_sk (np.ndarray): (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        Modified in-place:
            - d_ps_values_ds_sk (np.ndarray): (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        """
        
        # TODO: Remove this check from the release version, this is only here because for certain 
        # s_max cv_ode
        # fails to integrate and instead of raising an error it returns nans as ps_values. 
        # Thus, we stop it before 
        # sending that nan ps_values to c++ and producting a core dump.
        # if np.isnan(ps_values[0]):
        #     # This will allow us to get the results so far.
        #     return -1

        d_ps_values_ds = self.rhs_pde(s, ps_values)
        d_ps_values_ds_sk[:] = d_ps_values_ds.flatten()
        return 0

    def rhs_pde(self, s, ps_values):
        """
        This function is intended to be called to debug, specially to compare between the timescaled version with factor one and the un-scaled version.
        Args:
            - s (float): value of how far along we are in the deformation
            - ps_values (np.ndarray): ( (p-1) * 2*N , 1 )
        Returns:
            - d_ps_values_ds (np.ndarray): (2*N*(p-1)) : flattened dXi/ds not considering the boundary
                conditions
        """
        Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)

        if self.mode == "general":
            self.aghf_wrapper.compute_AGHF_RHS_no_timescaling(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
        # modified here, added a phase1 mode
        elif self.mode == "phase1":
            self.aghf_wrapper.compute_AGHF_RHS_PHASE1(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
            # This is the code that will be used with the new formulation of the barrier function
            # Update with the new compute_AGHF_RHS, with scaling factor invovled
            
            # import pdb; pdb.set_trace()
        elif self.mode == "spiral":
            self.aghf_wrapper.compute_AGHF_RHS_spiral(Xi_e, dXi_e, ddXi_e, self.p - 1, self.dXi_e_ds)
        elif self.mode == "doubleint":
            self.aghf_wrapper.compute_AGHF_RHS_doubleint(Xi_e, dXi_e, ddXi_e, self.p - 1, self.dXi_e_ds)
        elif self.mode == "doubleint_vel_cons":
            self.aghf_wrapper.compute_AGHF_RHS_doubleint_vel_cons(Xi_e, dXi_e, ddXi_e, self.p - 1, 
                                                            self.dXi_e_ds)

        d_ps_values_ds = self.decode_evol(self.dXi_e_ds)

        if self.print_debug:
            Xi, dXi, ddXi = self.get_Xi_dXi_ddXi(ps_values)
            action_functional = self.get_action_functional(Xi, dXi)
            
            log_string = "s_value value: %f norm(dxds): %f Actional: %f" % \
                (s, np.linalg.norm(d_ps_values_ds), action_functional)
            print(log_string)
            with open(self.log_fn, 'a') as log_file:
                print(log_string, file=log_file)

        return d_ps_values_ds

    def rhs_pde_scikits_timescaling_ALM(self, s, ps_values_combined, d_ps_values_ds_sk):
        """Args:
        s: float: deformation parameter value
        ps_values_combined: np.ndarray: flattened [states; multipliers] of shape ((p-1) * (2*N + 2*N),)
        d_ps_values_ds_sk: np.ndarray: output derivatives (modified in-place)"""
        #ipdb.set_trace()
        if np.isnan(ps_values_combined[0]):
            return -1
        
        d_ps_values_ds_combined = self.rhs_pde_timescaling_ALM(s, ps_values_combined)#<-THIS LINE THROWS IT
        
        d_ps_values_ds_sk[:] = d_ps_values_ds_combined.flatten()

        return 0
    
    
    def rhs_pde_timescaling_ALM(self, s, ps_values_combined):
        """Args:
        s: float: deformation parameter value  
        ps_values_combined: np.ndarray: flattened [states; multipliers] 
    
        Returns:
        d_ps_values_ds_combined: np.ndarray: combined derivatives [dstates/ds; dmu/ds]"""

       
        # Extract dimensions
        
        n_states = 2 * self.N
        #n_multipliers =self.pset.get_dimensions()['n_multipliers']
        
        interior_nodes = self.p -1
        
        dims = self.pset.get_dimensions()
        n_mu_cheby = dims['n_multipliers']
        n_mu_cheby_flat = n_mu_cheby * interior_nodes
        

        
        n_states_flat = interior_nodes * n_states # <-dynamic variant that should hypothetically work better
        ps_values_states_only = ps_values_combined[:n_states_flat]

        if self.use_interpolation:
            ps_values_mu_cheby_only = ps_values_combined[n_states_flat:n_states_flat + n_mu_cheby_flat]
            ps_values_mu_interp_only = ps_values_combined[n_states_flat + n_mu_cheby_flat:]
        else:
            ps_values_mu_cheby_only = ps_values_combined[n_states_flat:]
            ps_values_mu_interp_only = None
        #ps_values_mu_only = ps_values_combined[n_states_flat:]
        
        Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values_states_only.reshape(-1,1))
        
        
        #mu_e, dmu_e, ddmu_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf = self.get_mu_dmu_ddmu_evol(ps_values_mu_only.reshape(-1,1))
        mu_cheby_e, dmu_cheby_e, ddmu_cheby_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf = self.get_mu_dmu_ddmu_evol(
        ps_values_mu_cheby_only.reshape(-1, 1))

        # # Handle unconstrained case (no multipliers)
        # if n_mu_cheby == 0 and not self.use_interpolation:
        #     #sending an empty dual var to C++ will throw a segafault, or something like that
            
        #     # Option 2: Create dummy multipliers to pass to existing C++ code
        #     dummy_mu = np.zeros((interior_nodes, 1), dtype=np.double, order='F')
        #     dummy_dmu_ds = np.zeros((interior_nodes, 1), dtype=np.double, order='F')
        #     ipdb.set_trace()
        #     if self.mode == "ALM":
        #         self.aghf_wrapper.compute_AGHF_RHS_ALM(
        #             Xi_e, dXi_e, ddXi_e,  self.p - 1,
        #             X0_dX0_ddX0, Xf_dXf_ddXf,
        #                 self.dXi_e_ds
        #         )
        #     elif self.mode == "ALM_phase1":
        #         self.aghf_wrapper.compute_AGHF_RHS_ALM_PHASE1(
        #             Xi_e, dXi_e, ddXi_e,  self.p - 1,
        #             X0_dX0_ddX0, Xf_dXf_ddXf,
        #             self.dXi_e_ds
        #         )
            
        #     d_ps_values_states_ds = self.decode_evol(self.dXi_e_ds)
        #     # No multipliers to return, just states
        #     return d_ps_values_states_ds
        
        
        
        if self.mode == "ALM":
            self.aghf_wrapper.compute_AGHF_RHS_ALM(
            Xi_e, dXi_e, ddXi_e, mu_cheby_e, self.p - 1,
            X0_dX0_ddX0, Xf_dXf_ddXf,
            self.dXi_e_ds, self.dmu_e_ds  # Both state and multiplier derivatives
            )
            
            
        elif self.mode == "ALM_phase1":
            self.aghf_wrapper.compute_AGHF_RHS_ALM_PHASE1(
            Xi_e, dXi_e, ddXi_e, mu_cheby_e, self.p - 1,
            X0_dX0_ddX0, Xf_dXf_ddXf,
            self.dXi_e_ds, self.dmu_e_ds)
            
            # kappa = 0.01
            # dt_mu = 1e-1  # pseudo-step along s
            # rhs = self.dmu_e_ds.copy()  # use RHS from C++
            # mu_new = (mu_e + dt_mu * rhs) / (1.0 + dt_mu * kappa)
            # mu_new = np.maximum(0.0, mu_new)  # enforce mu >= 0
            # self.dmu_e_ds[:] = (mu_new - mu_e) / dt_mu
        
        # NEW: Add interpolation contribution if enabled (works for both ALM and ALM_phase1)
        if self.use_interpolation:
            mu_interp_e = self.get_mu_interp_evol(ps_values_mu_interp_only)
            
            
            # Call C++ interpolation (modifies self.dXi_e_ds in-place, computes dmu_interp_ds)
            self.aghf_wrapper.compute_AGHF_RHS_ALM_Interpolation(
                Xi_e, dXi_e, ddXi_e, mu_interp_e,
                self.p - 1, X0_dX0_ddX0, Xf_dXf_ddXf,
                self.dXi_e_ds,  # Modified in-place-Adds interpolation contribution to trajectory RHS
                self.dmu_interp_ds)
            


        
        #self.dmu_e_ds = np.maximum(self.dmu_e_ds, 0)
        #self.dmu_e_ds = 1e4*self.dmu_e_ds #punt cheby multipliers
        # primal_rms = np.sqrt(np.mean(self.dXi_e_ds**2))
        # dual_rms = np.sqrt(np.mean(self.dmu_e_ds**2))
        # scaling_factor = primal_rms / dual_rms
        # self.dmu_e_ds = scaling_factor * self.dmu_e_ds
        #print("what do we have here?")
        

        
        #ipdb.set_trace()
        # xrhs_max = np.max(np.abs(self.dXi_e_ds))
        # print("max(dx/ds):",xrhs_max)
        # print("#######################################")

      
        
        
        d_ps_values_states_ds = self.decode_evol(self.dXi_e_ds)

        # Decode multiplier derivatives  
        #d_ps_values_multipliers_ds = self.decode_mu_evol(self.dmu_e_ds)
        d_ps_values_mu_cheby_ds = self.decode_mu_evol(self.dmu_e_ds)
        #ipdb.set_trace()
        #d_ps_values_ds_combined = np.vstack([d_ps_values_states_ds, d_ps_values_multipliers_ds])
        if self.use_interpolation:
            print(f"Is this thing working?")
            # Enforce non-negativity on interpolation multipliers
            self.dmu_interp_ds = np.maximum(self.dmu_interp_ds, 0) #might wanna punt it as well
            #self.dmu_interp_ds = 1e8*self.dmu_interp_ds

            
            # Decode interpolation multiplier derivatives
            d_ps_values_mu_interp_ds = self.decode_mu_interp_evol(self.dmu_interp_ds)
            
            # Stack all three: [states; mu_cheby; mu_interp]
            d_ps_values_ds_combined = np.vstack([
                d_ps_values_states_ds,
                d_ps_values_mu_cheby_ds,
                d_ps_values_mu_interp_ds
            ])
        else:
            # Original: just [states; mu_cheby]
            d_ps_values_ds_combined = np.vstack([
                d_ps_values_states_ds,
                d_ps_values_mu_cheby_ds
            ])
        
        #ipdb.set_trace()
        #if self.print_debug:
        #COMMENT THIS OUT
        # if self.last_logged_s is None or (s > 0 and s / max(self.last_logged_s, 1e-12) >= 2):
        #     Xi, dXi, ddXi = self.get_Xi_dXi_ddXi(ps_values_states_only)
        #     action_functional = self.get_action_functional(Xi, dXi)
        #     log_string = f"s: {s:.8f} Action: {action_functional:.6f} "
        #     print(log_string)
        #     # with open(self.log_fn, 'a') as log_file:
        #     #     print(log_string, file=log_file)
        #     self.last_logged_s = s
            # Xi, dXi, ddXi = self.get_Xi_dXi_ddXi(ps_values_states_only)
            # action_functional = self.get_action_functional(Xi, dXi)
            # mu_norm = np.linalg.norm(ps_values_mu_only)
            
            # # log_string = "s: %f norm(dxds): %f norm(dmu/ds): %f Action: %f mu_norm: %f" % \
            # #     (s, np.linalg.norm(d_ps_values_states_ds), np.linalg.norm(d_ps_values_multipliers_ds), 
            # #     action_functional, mu_norm)
            # log_string = "s:  %f Action: " % \
            #     (s, 
            #     action_functional)
            # print(log_string)
            # with open(self.log_fn, 'a') as log_file:
            #     print(log_string, file=log_file)


        

        # Xi, dXi, ddXi = self.get_Xi_dXi_ddXi(ps_values_states_only)
        # action_functional = self.get_action_functional(Xi, dXi)
        # mu_norm = np.linalg.norm(ps_values_mu_only)
            
        # log_string = "s: %f norm(dxds): %f norm(dmu/ds): %f Action: %f mu_norm: %f" % \
        #         (s, np.linalg.norm(d_ps_values_states_ds), np.linalg.norm(d_ps_values_multipliers_ds), 
        #         action_functional, mu_norm)
        # print(log_string)
            


        #ipdb.set_trace()
        return d_ps_values_ds_combined
   
    def decode_mu_evol(self,mu_e):
        return mu_e.T.flatten().reshape(-1, 1)
    
    def get_mu_interp_evol(self, ps_values_mu_interp_flat):
        """Reshape flattened interpolation multipliers to (n_interpolation × n_constraints)
        
        Args:
            ps_values_mu_interp_flat: shape (n_interp_constraints_total, 1)
        
        Returns:
            mu_interp_matrix: shape (n_interpolation, n_interp_constraints_per_point)
        """

        reshaped = ps_values_mu_interp_flat.reshape(self.n_interpolation, 
                                                 self.n_interp_constraints_per_point, 
                                                 order='C')
        return np.asarray(reshaped, dtype=np.double, order='F')

    def decode_mu_interp_evol(self, dmu_interp_ds_matrix):
        """Flatten interpolation multiplier derivatives back to ps_values format
        
        Args:
            dmu_interp_ds_matrix: shape (n_interpolation, n_interp_constraints_per_point)
        
        Returns:
            flattened: shape (n_interp_constraints_total, 1)
        """
        return dmu_interp_ds_matrix.flatten(order='C').reshape(-1, 1)  # Row-major! 

    def get_mu_dmu_ddmu_evol(self, ps_values_multipliers):
        """
        Args:
        ps_values_multipliers: np.ndarray: [n_multipliers, p-1] -if we are modelling this after x,dx evol, then we will take in a vector

        Returns:
        mu_e: np.ndarray: [p-1, n_multipliers] multipliers (interior only)
        dmu_e: np.ndarray: [p-1, n_multipliers] first derivatives (interior only)  
        ddmu_e: np.ndarray: [p-1, n_multipliers] second derivatives (interior only)
        mu0_dmu0_ddmu0: np.ndarray: [3, n_multipliers] boundary conditions at initial point
        muf_dmuf_ddmuf: np.ndarray: [3, n_multipliers] boundary conditions at final point
        """
        #ps_values_multipliers_reshaped = ps_values_multipliers.T.reshape(-1, 1)  # [(p-1)*2*N, 1]

        mu_full = self.encode_mu(ps_values_multipliers)  

        # mu_max = np.max(np.abs(mu_full))
        # # print(f"Max |mu|: {mu_max:.2e}")
        
        # if mu_max > 1e6:
        #     print("WARNING: Extreme multiplier values detected!")
        n_multipliers = self.pset.get_dimensions()['n_multipliers']
        # Check differentiation matrix conditioning
        # D_cond = np.linalg.cond(self.D)
        # print(f"D matrix condition number: {D_cond:.2e}")
        dmu_full = np.dot(self.D, mu_full).astype(dtype=np.double, order='F')   # [p+1, 2*N]
        ddmu_full = np.dot(self.D2, mu_full).astype(dtype=np.double, order='F') # [p+1, 2*N]

        # Extract interior nodes only (excluding boundaries)
        mu_e = np.asfortranarray(mu_full[1:-1, :]) 
        #ipdb.set_trace()   # [p-1, 2*N]
        dmu_e = np.asfortranarray(dmu_full[1:-1, :])  # [p-1, 2*N] 
        ddmu_e = np.asfortranarray(ddmu_full[1:-1, :]) # [p-1, 2*N]

        mu0 = np.asfortranarray(mu_full[-1, :])   # Initial point (last row)
        dmu0 = np.asfortranarray(dmu_full[-1, :])
        ddmu0 = np.asfortranarray(ddmu_full[-1, :])
        muf = np.asfortranarray(mu_full[0, :])    # Final point (first row)
        dmuf = np.asfortranarray(dmu_full[0, :]) 
        ddmuf = np.asfortranarray(ddmu_full[0, :])
        mu0_dmu0_ddmu0 = np.vstack((mu0, dmu0, ddmu0)).astype(dtype=np.double, order='F')
        muf_dmuf_ddmuf = np.vstack((muf, dmuf, ddmuf)).astype(dtype=np.double, order='F')
        
        
        return mu_e, dmu_e, ddmu_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf
    
    def encode_mu(self,ps_values_multipliers):
        """
        Args:
        ps_values_multipliers: np.ndarray: [(p-1)*n_multipliers, 1] multiplier ps_values

        Returns:
        mu_full: np.ndarray: [p+1, n_multipliers] full multiplier trajectory 
        """
        n_multipliers = self.pset.get_dimensions()['n_multipliers']
        # Reshape to matrix form (same as aps_helper in encode)
        amu_helper = np.reshape(ps_values_multipliers, (self.p - 1, n_multipliers), 'F')
        # For multipliers, use zero boundary conditions, TEMP FIX
        # (Multipliers typically start and end at zero or small values)
        mu_boundary_f = np.zeros((1, n_multipliers))  # Final boundary
        mu_boundary_0 = np.zeros((1, n_multipliers))  # Initial boundary

        # Stack in same order as encode: [final; interior; initial]
        mu_full = np.vstack([mu_boundary_f, amu_helper, mu_boundary_0]) 

        return mu_full
    
    def rhs_pde_scikits_timescaling(self, s, ps_values, d_ps_values_ds_sk):
        """
        This function is called by the scikits ODE solver to compute the right hand side of the 
        PDE.
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
            d_ps_values_ds_sk: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        Modified in-place:
            d_ps_values_ds_sk: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        
        """
        
        # TODO: Remove this check from the release version, this is only here because for certain 
        # s_max cv_ode
        # fails to integrate and instead of raising an error it returns nans as ps_values. 
        # Thus, we stop it before 
        # sending that nan ps_values to c++ and producting a core dump.
        if np.isnan(ps_values[0]):
            # This will allow us to get the results so far.
            return -1

        d_ps_values_ds = self.rhs_pde_timescaling(s, ps_values)
        d_ps_values_ds_sk[:] = d_ps_values_ds.flatten()
        return 0

    def rhs_pde_timescaling(self, s, ps_values):
        """
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
        Retuns:
            d_ps_values_ds: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary
                conditions
        """
        Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)
        # print(f"s: {s}")
        
        if self.mode == "general":
            # This is the code that will be used with the new formulation of the barrier function
            # Update with the new compute_AGHF_RHS, with scaling factor invovled
            self.aghf_wrapper.compute_AGHF_RHS(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
        if self.mode == "alm":
            # This is the code that will be used with the new formulation of the barrier function
            # Update with the new compute_AGHF_RHS, with scaling factor invovled
            print(f"Access \n")
            self.aghf_wrapper.compute_AGHF_RHS(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds, self.dmu_ds)
        elif self.mode == "phase1": # need to scale this phase1
            self.aghf_wrapper.compute_AGHF_RHS_PHASE1(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
        elif self.mode == "spiral":
            self.aghf_wrapper.compute_AGHF_RHS_spiral(Xi_e, dXi_e, ddXi_e, self.p - 1, self.dXi_e_ds)
        elif self.mode == "doubleint":
            self.aghf_wrapper.compute_AGHF_RHS_doubleint(Xi_e, dXi_e, ddXi_e, self.p - 1, self.dXi_e_ds)
        elif self.mode == "doubleint_vel_cons":
            self.aghf_wrapper.compute_AGHF_RHS_doubleint_vel_cons(Xi_e, dXi_e, ddXi_e, self.p - 1, 
                                                            self.dXi_e_ds)

        d_ps_values_ds = self.decode_evol(self.dXi_e_ds)


        if self.print_debug:
            # ipdb.set_trace()
            # means we compute the lagrangian and print stuff for all attempted steps
            # Xi_e, dXi_e, ddXi_e = self.get_Xi_dXi_ddXi_evol(ps_values)
            Xi, dXi, ddXi = self.get_Xi_dXi_ddXi(ps_values)
            action_functional = self.get_action_functional(Xi, dXi)
            
            log_string = "s_value value: %f norm(dxds): %f Actional: %f" % \
                (s, np.linalg.norm(d_ps_values_ds), action_functional)
            print(log_string)
            with open(self.log_fn, 'a') as log_file:
                print(log_string, file=log_file)

        # import sys; exit(1)
        return d_ps_values_ds
    
    def compute_jacobian(self, s, ps_values, h=1e-8):
        """
        Computes the Jacobian of the rhs_pde function using central difference scheme.
        NOTE: THIS IS ONLY USED FOR DEBUGGING PURPOSES!
        
        Args:
            - s (float): value of how far along we are in the deformation
            - ps_values (np.ndarray): ( (p-1) * 2*N , 1 )
            - h (float): perturbation size for finite difference
        
        Returns:
            - jacobian (np.ndarray): Jacobian matrix of shape ((p-1) * 2*N, (p-1) * 2*N)
        """
        n = ps_values.shape[0]
        jacobian = np.zeros((n, n))

        for i in range(n):
            ps_values_pos = np.copy(ps_values)
            ps_values_neg = np.copy(ps_values)
            
            ps_values_pos[i] += h
            ps_values_neg[i] -= h
            f_pos = self.rhs_pde(s, ps_values_pos).reshape(-1)
            f_neg = self.rhs_pde(s, ps_values_neg).reshape(-1)
            
            jacobian[:, i] = (f_pos - f_neg) / (2 * h)
        
        return jacobian
        
    def jac_rhs_pde_scikits(self, s, ps_values, d_ps_values_ds, J):
        """
        Args:
            - s (float): value of how far along we are in the deformation
            - ps_values (np.ndarray): ( (p-1) * 2*N , 1 )
            - d_ps_values_ds (np.ndarray): (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        Modified in-place:
            - J (np.ndarray): (2 * N * (p-1), 2 * N * (p-1)): jacobian matrix that will be modified in place
        """

        Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)
        self.aghf_wrapper.compute_PSAGHF_jac_no_timescaling(Xi_e, dXi_e, ddXi_e, self.p - 1, X0_dX0_ddX0, Xf_dXf_ddXf, self.J_rhs)
        J[:, :] = self.J_rhs[:, :]
        return 0
    
    def compute_d_ps_values_ds(self, Xi_e, mu_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf):
        """
        Computes the derivative of the ps values with respect to s.
        This method computes the derivative of the ps values with respect to s
        based on the mode specified. It uses different AGHF (Adaptive Generalized
        Harmonic Function) RHS (Right-Hand Side) computation methods depending on -> Brand New Definition for AGHF
        the mode.
        Args:
            - Xi_e (np.ndarray): ( (p-1), 2*N)
            - dXi_e (np.ndarray): ( (p-1), 2*N) : The first derivative of Xi_e values.
            - ddXi_e (np.ndarray): ( (p-1), 2*N): The second derivative of Xi_e values.
        Returns:
            - d_ps_values_ds (np.ndarray): ( (p-1) * 2*N , 1 ) : The derivative of the ps values with respect to s.
        """
        if self.mode == "general":
            print(f"self.mode IS:",self.mode)
            self.aghf_wrapper.compute_AGHF_RHS(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
        elif self.mode == "ALM":
            # print(f"self.mode IS:",self.mode)
            # self.aghf_wrapper.compute_AGHF_RHS_ALM(
            # Xi_e, dXi_e, ddXi_e, mu_e, self.p - 1,
            # X0_dX0_ddX0, Xf_dXf_ddXf,
            # self.dXi_e_ds, self.dmu_e_ds  # Both state and multiplier derivatives
            # )
            # Debug all input arrays
            print("AM I IN THE WRONG PLACE")
            print("=== DEBUG: compute_AGHF_RHS_ALM inputs ===")
            print(f"Xi_e shape: {Xi_e.shape}, dtype: {Xi_e.dtype}")
            print(f"dXi_e shape: {dXi_e.shape}, dtype: {dXi_e.dtype}")
            print(f"ddXi_e shape: {ddXi_e.shape}, dtype: {ddXi_e.dtype}")
            print(f"mu_e shape: {mu_e.shape}, dtype: {mu_e.dtype}")
            print(f"self.p - 1: {self.p - 1}")
            print(f"X0_dX0_ddX0 shape: {X0_dX0_ddX0.shape}, dtype: {X0_dX0_ddX0.dtype}")
            print(f"Xf_dXf_ddXf shape: {Xf_dXf_ddXf.shape}, dtype: {Xf_dXf_ddXf.dtype}")
            print(f"self.dXi_e_ds shape: {self.dXi_e_ds.shape}, dtype: {self.dXi_e_ds.dtype}")
            print(f"self.dmu_e_ds shape: {self.dmu_e_ds.shape}, dtype: {self.dmu_e_ds.dtype}")
            
            # Check for invalid values
            arrays_to_check = [
                ("Xi_e", Xi_e), ("dXi_e", dXi_e), ("ddXi_e", ddXi_e), ("mu_e", mu_e),
                ("X0_dX0_ddX0", X0_dX0_ddX0), ("Xf_dXf_ddXf", Xf_dXf_ddXf),
                ("self.dXi_e_ds", self.dXi_e_ds), ("self.dmu_e_ds", self.dmu_e_ds)
            ]
            
            # for name, arr in arrays_to_check:
            #     if np.any(np.isnan(arr)):
            #         print(f"WARNING: NaN values found in {name}")
            #     if np.any(np.isinf(arr)):
            #         print(f"WARNING: Inf values found in {name}")
            #     print(f"{name} range: [{np.min(arr):.6f}, {np.max(arr):.6f}]")
            print("WHAT?")
            # Check dimensions match expected
            expected_xi_rows = self.p - 1
            print(f"Expected Xi_e rows: {expected_xi_rows}, actual: {Xi_e.shape[0]}")
            print("scooby doooo")
            try:
                print("IS THIS THE CRIMINAL")
                self.aghf_wrapper.compute_AGHF_RHS_ALM(
                    Xi_e, dXi_e, ddXi_e, mu_e, self.p - 1,
                    X0_dX0_ddX0, Xf_dXf_ddXf,
                    self.dXi_e_ds, self.dmu_e_ds
                )
                print("No???????????")
                
            except Exception as e:
                print(f"CRASH: compute_AGHF_RHS_ALM failed")
                print(f"Error: {e}")
                raise
        elif self.mode == "doubleint":
            self.aghf_wrapper.compute_AGHF_RHS_doubleint(Xi_e, dXi_e, ddXi_e, self.p - 1 , self.dXi_e_ds)
        elif self.mode == "spiral":
            self.aghf_wrapper.compute_AGHF_RHS_spiral(Xi_e, dXi_e, ddXi_e, self.p - 1 , self.dXi_e_ds)
        elif self.mode == "doubleint_vel_cons":
            self.aghf_wrapper.compute_AGHF_RHS_doubleint_vel_cons(Xi_e, dXi_e, ddXi_e, self.p - 1 , 
                                                            self.dXi_e_ds)
        elif self.mode == "phase1":
            self.aghf_wrapper.compute_AGHF_RHS_PHASE1(Xi_e, dXi_e, ddXi_e, self.p - 1, X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
        elif self.mode == "ALM_phase1":
            print("istg")
            self.aghf_wrapper.compute_AGHF_RHS_ALM_PHASE1(
            Xi_e, dXi_e, ddXi_e, mu_e, self.p - 1,
            X0_dX0_ddX0, Xf_dXf_ddXf,
            self.dXi_e_ds, self.dmu_e_ds)
            
        else:
            raise ValueError('''mode has to be "general" or in ["spiral", "doubleint", 
                             "doubleint_vel_cons"].''')
 
        d_ps_values_ds = self.decode_evol(self.dXi_e_ds)
        return d_ps_values_ds
    def jac_rhs_pde_scikits_timescaling(self, s, ps_values, d_ps_values_ds, J):
        """
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
            d_ps_values_ds: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        Modified in-place:
            J: np.ndarray: (2 * N * (p-1), 2 * N * (p-1)): jacobian matrix that will be modified in place
        """

        Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)
        if self.mode == "phase1":
            self.aghf_wrapper.compute_PSAGHF_jac_PHASE1(Xi_e, dXi_e, ddXi_e, self.p - 1, X0_dX0_ddX0, Xf_dXf_ddXf, self.J_rhs)
        else:
            self.aghf_wrapper.compute_PSAGHF_jac(Xi_e, dXi_e, ddXi_e, self.p - 1, X0_dX0_ddX0, Xf_dXf_ddXf, self.J_rhs)
        J[:, :] = self.J_rhs[:, :]
        return 0
    

    def get_mu_spec_t(self, ps_values_mu,pset, t):
        """
        NOTE: This follows the control extraction the way it is done in Matlab.
        Args:
            - ps_values (np.ndarray): pseudo spectral values that we are evolving: ( (p-1) * 2*N , 1 )
            - t (np.ndarray): time at which we want values of the trajectory, has to be [-1, 1] : (l,)
        
        """
        
        # Containers where data will be stored
        # X_spec_t = np.zeros(shape = (t.shape[0], self.N * 2) ) # q
        # Xd_spec_t = np.zeros(shape = (t.shape[0], self.N * 2) ) # qd
        # Get the pseudo-spectral values at the chebyshev nodes
        
        if pset.get_dimensions()['n_multipliers'] == 0:
            return np.zeros((len(t), 0), dtype=np.double, order='F')
        mu_c = self.encode_mu(ps_values_mu)
        
        q_mat = self.get_q_mat(t)
        mu_spec_t = np.zeros((len(t), pset.get_dimensions()['n_multipliers']))
      
        for ii in range(pset.get_dimensions()['n_multipliers']):  #we looped over self.N*2 oroginally....why? i have no idea pset.get_dimensions()['n_multipliers']
            mu_spec_t[:, ii] = q_mat @ self.get_cheb_coeffs( mu_c[:, ii] )#---. this loop!
            
        
        return mu_spec_t
    def get_action_functional_with_ALM(self, ps_values_states_only,ps_values_mu_only,dt,phase="phase2",ps_values_mu_interp = None):
        """
        Calculate the action functional with barriers for given Xi and dXi.
        THIS DEFinition IS KINDA WRONG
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
        interp_indices = None
        mu_interp = None
        #print(f"WE HAVE ENTERED ACT FUNC WITH ALM")
        num_steps = int((2 / dt) + 1)
        t = np.linspace(self.cheb_t[0], self.cheb_t[-1], num_steps)
        X_spec_t, Xd_spec_t = self.get_X_Xd_spec_t(ps_values_states_only, t)
        mu_spec_t = self.get_mu_spec_t(ps_values_mu_only,self.pset,t)


        n_interpolation = self.n_interpolation

        t_interpolation = np.array([
        (2.0 * (ii + 1) - n_interpolation - 1.0) / (n_interpolation + 1.0)
        for ii in range(n_interpolation)
        ])

        if ps_values_mu_interp is not  None:
            interp_indices = np.array([np.argmin(np.abs(t - val)) for val in t_interpolation])
            mu_interp= self.get_mu_interp_evol(ps_values_mu_interp)
            mu_interp = np.ascontiguousarray(mu_interp)
        
        total_L, total_b, total_L_b = 0, 0, 0
        total_b_interp = 0  # Additional barrier with mu_interp
        
        for i in range(len(t)):
            L, b, L_b = 0, 0, 0 #just call it b man
            if phase == "phase1":
                if (t[i] != self.cheb_t[0] or t[i] != self.cheb_t[-1]):
                    #print(f"ABOUT TO ENTER aghf_wrapper.update_L_with_ALM")
                    
                    L, b, L_b = self.aghf_wrapper.update_L_with_ALM_phase1(X_spec_t[i], Xd_spec_t[i],mu_spec_t[i], False)

            if phase == "phase2":
                if (t[i] != self.cheb_t[0] or t[i] != self.cheb_t[-1]):
                    #print(f"ABOUT TO ENTER aghf_wrapper.update_L_with_ALM")
                    
                    L, b, L_b = self.aghf_wrapper.update_L_with_ALM(X_spec_t[i], Xd_spec_t[i],mu_spec_t[i], False)

            if mu_interp is not None and i in interp_indices:
                mu_idx = np.where(interp_indices == i)[0][0]  # Get position in mu_interp
                _, b_interp, _ = self.aghf_wrapper.update_L_with_ALM(X_spec_t[i], Xd_spec_t[i], mu_interp[mu_idx], False)
                print(f"WHAT!")
                total_b_interp += b_interp * dt

            # else: not doing engpoints
            #     L, b, L_b = self.aghf_wrapper.update_L_with_barrier(X_spec_t[i], Xd_spec_t[i], False)
            #not the best way to integrate stuff?
            total_L += L * dt
            total_b += b * dt
            total_L_b += L_b * dt

        return total_L, total_b + total_b_interp, total_L_b + total_b_interp

    def get_action_functional_with_barrier(self, ps_values, dt):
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
        t = np.linspace(self.cheb_t[0], self.cheb_t[-1], num_steps)
        X_spec_t, Xd_spec_t = self.get_X_Xd_spec_t(ps_values, t)

        total_L, total_b, total_L_b = 0, 0, 0

        for i in range(len(t)):
            L, b, L_b = 0, 0, 0

            if (t[i] == self.cheb_t[0] or t[i] == self.cheb_t[-1]):
                L, b, L_b = self.aghf_wrapper.update_L_with_barrier(X_spec_t[i], Xd_spec_t[i], True)
            else:
                L, b, L_b = self.aghf_wrapper.update_L_with_barrier(X_spec_t[i], Xd_spec_t[i], False)
            #not the best way to integrate stuff?
            total_L += L * dt
            total_b += b * dt
            total_L_b += L_b * dt

        return total_L, total_b, total_L_b
    

    def get_action_functional(self, Xi, dXi):
        """
        Calculate the action functional for given Xi and dXi.

        This method computes the action functional by integrating the provided 
        integrand function over a specified range, ignoring the boundaries.

        Parameters:
            - Xi (np.ndarray): The state variable for which the action functional is to be computed.
            - dXi (np.ndarray): The derivative of the state variable Xi.

        Returns:
            - The computed value of the action functional (float)
        """
        integrand_lam = lambda t: self.integrand_action_functional(t, Xi, dXi)
        # When integrating for the lagrangian we ignore the boundaries.
        action_functional = integrate.quad(integrand_lam, self.cheb_t[-2], self.cheb_t[1],
                                           epsabs=self.abs_tol_lagr, 
                                           epsrel=self.rel_tol_lagr)[0]
        return action_functional

    def integrand_action_functional(self, t, Xi, dXi):
        # NOTE: In the future this will be computed in c++.
        """
        Computes the lagrangian for any t
        Args:
            - t (float): time
            - Xi (np.ndarray): ( (p+1) , 2 * N)
            - dXi (np.ndarray): ( (p+1) , 2 * N): time derivative of Xi
        """
        base_time = self.get_q_mat(np.array([t])).squeeze()

        X = np.zeros(shape=(1, 2 * self.N))
        dX = np.zeros(shape=(1, 2 * self.N))

        for ii in range(2 * self.N):
            X[0, ii] = base_time @ self.get_cheb_coeffs(Xi[:, ii])
            dX[0, ii] = base_time @ self.get_cheb_coeffs(dXi[:, ii])
        L_store = np.zeros(1)
        self.update_L(X, dX, L_store)
        return L_store[0]

    def update_L(self, X, dX, L_store):
        # NOTE: In the future this will be computed in c++.
        # NOTE: This does not take into account any kind of barrier function.
        """
        Updates L_store with the value of the lagrangian.
        Args:
            - X: (num_samples, 2*N) : each row corresponds to a state
            - dX: (num_samples, 2*N) : each row corresponds to a time derivative state
        Modified in-place:
            - L_store: (num_samples,): each value corresponds to the lagrangian for that sample
        """
        u = np.zeros(self.N)
        dX_minus_Fd = np.zeros(2 * self.N)
        K_diag = np.eye(self.N) * self.k
        G = np.eye(2 * self.N)
        D = np.eye(self.N)
        data = self.model.createData()
        G[ : self.N, : self.N ] = K_diag
        num_samples = X.shape[0]

        # import ipdb; ipdb.set_trace()

        for ii in range(num_samples):
            # Extract
            X_p1 = X[ ii, : self.N ]
            X_p2 = X[ ii, self.N : ]
            dX_p1 = dX[ ii, : self.N ]
            dX_p2 = dX[ ii, self.N : ]
            
            # Compute acceleration
            ddQ = pin.aba(self.model, data, X_p1, X_p2, u)
            
            # Compute parts of the lagrangian
            dX_minus_Fd[ : self.N ] = dX_p1 - X_p2
            dX_minus_Fd[ self.N : ] = dX_p2 - ddQ
            
            # Compute the mass matrix and update G
            pin.crba(self.model, data, X_p1)
            D[:, :] = data.M
            G[self.N : self.N + self.N, self.N : self.N + self.N] = np.dot(D, D)
            L_store[ii] = dX_minus_Fd.T @ G @ dX_minus_Fd

class PostAghf(Aghf):
    def __init__(self, fp_result, fp_urdf=None, mode="ALM"):
        
        """
        Initializes the AGHF class with the given result file path or ResultBase instance.
        Args:
            - fp_result (str or ResultBase): The file path to the result pickle file or a ResultBase instance.
            - fp_urdf (str, optional): The file path to the URDF file. Defaults to None.
            - mode (str, optional): The mode of operation. Defaults to "general".
        """
        # Have not considered the case where the stored pickle is a list of dictionaries
        # versus when each pickle is a dictionary.

        # `temp_result` can be a List[Result] or Result
        # List[Result] means that we used Experiment.run_sequential with num_trials > 1
        # Result means that we used Experiment.run_sequential with num_trials = 1 OR Experiment.run_parallel

        # this is my hacky way to do a constructor overload
        if isinstance(fp_result, str):
            temp_result = load_from_pickle(fp_result)
        elif isinstance(fp_result, ResultBase):
            temp_result = fp_result
        else:
            raise ValueError("fp_result has to be a string or a ResultBase instance")
        
        self.s_span = None
        # This is a temporary thing
        self.first_result = None

        if isinstance(temp_result, list):
            print(f"ARE WE DOING THIS")
            self.pset = ParameterSetBase.create_instance_from_result(temp_result[0])
            self.first_result = temp_result[0]
            self.s_span = temp_result[0].s_span
            if hasattr(temp_result[0], "k_cons"):
                self.pset.c_cons = temp_result[0].c_cons
                self.pset.k_cons = temp_result[0].k_cons            
        else:
            # self.pset = ParameterSetBase.create_instance_from_result(temp_result)
            print(f"OR THIS")
            self.pset = temp_result.pset
            self.first_result = temp_result
            self.s_span = temp_result.s_span
            if hasattr(temp_result, "k_cons"):
                self.pset.c_cons = temp_result.c_cons
                self.pset.k_cons = temp_result.k_cons
        
        if fp_urdf:
            self.pset.fp_urdf = fp_urdf

        super().__init__(self.pset,mode=mode) #why
        self.mode = mode

        
    
    # def compute_d_ps_values_ds(self, Xi_e, mu_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf): WHY ARE THERE TWO OF THESE FUNCS??????????
    #     """
    #     Computes the derivative of the ps values with respect to s.
    #     This method computes the derivative of the ps values with respect to s
    #     based on the mode specified. It uses different AGHF (Adaptive Generalized
    #     Harmonic Function) RHS (Right-Hand Side) computation methods depending on -> Brand New Definition for AGHF
    #     the mode.
    #     Args:
    #         - Xi_e (np.ndarray): ( (p-1), 2*N)
    #         - dXi_e (np.ndarray): ( (p-1), 2*N) : The first derivative of Xi_e values.
    #         - ddXi_e (np.ndarray): ( (p-1), 2*N): The second derivative of Xi_e values.
    #     Returns:
    #         - d_ps_values_ds (np.ndarray): ( (p-1) * 2*N , 1 ) : The derivative of the ps values with respect to s.
    #     """
    #     if self.mode == "general":
    #         print(f"self.mode IS:",self.mode)
    #         self.aghf_wrapper.compute_AGHF_RHS(Xi_e, dXi_e, ddXi_e, self.p - 1 , X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
    #     elif self.mode == "ALM":
    #         # print(f"self.mode IS:",self.mode)
    #         # self.aghf_wrapper.compute_AGHF_RHS_ALM(
    #         # Xi_e, dXi_e, ddXi_e, mu_e, self.p - 1,
    #         # X0_dX0_ddX0, Xf_dXf_ddXf,
    #         # self.dXi_e_ds, self.dmu_e_ds  # Both state and multiplier derivatives
    #         # )
    #         # Debug all input arrays
    #         print("=== DEBUG: compute_AGHF_RHS_ALM inputs ===")
    #         print(f"Xi_e shape: {Xi_e.shape}, dtype: {Xi_e.dtype}")
    #         print(f"dXi_e shape: {dXi_e.shape}, dtype: {dXi_e.dtype}")
    #         print(f"ddXi_e shape: {ddXi_e.shape}, dtype: {ddXi_e.dtype}")
    #         print(f"mu_e shape: {mu_e.shape}, dtype: {mu_e.dtype}")
    #         print(f"self.p - 1: {self.p - 1}")
    #         print(f"X0_dX0_ddX0 shape: {X0_dX0_ddX0.shape}, dtype: {X0_dX0_ddX0.dtype}")
    #         print(f"Xf_dXf_ddXf shape: {Xf_dXf_ddXf.shape}, dtype: {Xf_dXf_ddXf.dtype}")
    #         print(f"self.dXi_e_ds shape: {self.dXi_e_ds.shape}, dtype: {self.dXi_e_ds.dtype}")
    #         print(f"self.dmu_e_ds shape: {self.dmu_e_ds.shape}, dtype: {self.dmu_e_ds.dtype}")
            
    #         # Check for invalid values
    #         arrays_to_check = [
    #             ("Xi_e", Xi_e), ("dXi_e", dXi_e), ("ddXi_e", ddXi_e), ("mu_e", mu_e),
    #             ("X0_dX0_ddX0", X0_dX0_ddX0), ("Xf_dXf_ddXf", Xf_dXf_ddXf),
    #             ("self.dXi_e_ds", self.dXi_e_ds), ("self.dmu_e_ds", self.dmu_e_ds)
    #         ]
            
    #         for name, arr in arrays_to_check:
    #             if np.any(np.isnan(arr)):
    #                 print(f"WARNING: NaN values found in {name}")
    #             if np.any(np.isinf(arr)):
    #                 print(f"WARNING: Inf values found in {name}")
    #             print(f"{name} range: [{np.min(arr):.6f}, {np.max(arr):.6f}]")
            
    #         # Check dimensions match expected
    #         expected_xi_rows = self.p - 1
    #         print(f"Expected Xi_e rows: {expected_xi_rows}, actual: {Xi_e.shape[0]}")
            
    #         try:
                
    #             self.aghf_wrapper.compute_AGHF_RHS_ALM(
    #                 Xi_e, dXi_e, ddXi_e, mu_e, self.p - 1,
    #                 X0_dX0_ddX0, Xf_dXf_ddXf,
    #                 self.dXi_e_ds, self.dmu_e_ds
    #             )
                
    #         except Exception as e:
    #             print(f"CRASH: compute_AGHF_RHS_ALM failed")
    #             print(f"Error: {e}")
    #             raise
    #     elif self.mode == "doubleint":
    #         self.aghf_wrapper.compute_AGHF_RHS_doubleint(Xi_e, dXi_e, ddXi_e, self.p - 1 , self.dXi_e_ds)
    #     elif self.mode == "spiral":
    #         self.aghf_wrapper.compute_AGHF_RHS_spiral(Xi_e, dXi_e, ddXi_e, self.p - 1 , self.dXi_e_ds)
    #     elif self.mode == "doubleint_vel_cons":
    #         self.aghf_wrapper.compute_AGHF_RHS_doubleint_vel_cons(Xi_e, dXi_e, ddXi_e, self.p - 1 , 
    #                                                         self.dXi_e_ds)
    #     elif self.mode == "phase1":
    #         self.aghf_wrapper.compute_AGHF_RHS_PHASE1(Xi_e, dXi_e, ddXi_e, self.p - 1, X0_dX0_ddX0, Xf_dXf_ddXf, self.dXi_e_ds)
    #     elif self.mode == "ALM_phase1":
    #         self.aghf_wrapper.compute_AGHF_RHS_ALM_PHASE1(
    #         Xi_e, dXi_e, ddXi_e, mu_e, self.p - 1,
    #         X0_dX0_ddX0, Xf_dXf_ddXf,
    #         self.dXi_e_ds, self.dmu_e_ds)
            
    #     else:
    #         raise ValueError('''mode has to be "general" or in ["spiral", "doubleint", 
    #                          "doubleint_vel_cons"].''')
 
    #     d_ps_values_ds = self.decode_evol(self.dXi_e_ds)
    #     return d_ps_values_ds
    
    def compute_joint_vel_dif(self, Xi_e, dXi_e):
        """
        Computes the maximum average absolute difference between the joint velocities.
        This function calculates the absolute differences between the elements of 
        `Xi_e` and `dXi_e` for the specified range of columns, then computes the 
        average of these absolute differences along the specified axis, and finally 
        returns the maximum value of these averages.
        Args:
            - Xi_e (np.ndarray): ( (p-1), 2*N)
            - dXi_e (np.ndarray): ( (p-1), 2*N) : The first derivative of Xi_e values.
        Returns:
            - res (float): The maximum average absolute difference between the joint velocities.
        """
        #compute_xp2_dxp1_dif
        # dif = Xi[:, self.N : ] - dXi[:,  : self.N ]
        # return np.linalg.norm(dif)

        # abs_dif = np.abs(Xi[:, self.N : ] - dXi[:,  : self.N ])        
        # n_elems = abs_dif.size
        # res = np.sum(abs_dif) / n_elems
        # return res
        
        abs_dif = np.abs(Xi_e[:, self.N : ] - dXi_e[:,  : self.N ])
        avg_abs_dif = np.sum(abs_dif, axis=0) / (self.p + 1)
        res = np.max(avg_abs_dif)

        return res
        
    def compute_joint_accel_dif(self, dXi_e, ddXi_e):
        """
        Computes the maximum average absolute difference between the joint accelerations.
        Args:
            - dXi_e (np.ndarray): ( (p-1) , 2 * N)
            - ddXi_e (np.ndarray): ( (p-1) , 2 * N)
        Returns:
            - res (float): The maximum average absolute difference between the joint accelerations.
        """
        abs_dif = np.abs(dXi_e[:, self.N : ] - ddXi_e[:,  : self.N ])
        avg_abs_dif = np.sum(abs_dif, axis=0) / (self.p + 1)
        res = np.max(avg_abs_dif)        
        return res    
    
    def compute_qdd(self, ps_values, dt):
        """
        Compute the position (q), velocity (qd), and acceleration (qdd) profiles over time.

        Parameters:
            - ps_values (np.ndarray): ( (p-1) * 2*N , 1 )
            - dt (float): The time step interval.

        Returns:
            - q (np.ndarray): (len(t), N)
            - qd (np.ndarray): (len(t), N)
            - qdd (np.ndarray): (len(t), N)
            - t (np.ndarray): len(t)
            
        """
        num_points = int((2 / dt) + 1) 
        t = np.linspace(-1, 1, num_points)        

        # q, qd, qdd = self.get_q_qd_qdd(ps_values, t)

        X_spec_t, Xd_spec_t = self.get_X_Xd_spec_t(ps_values, t)
        q = X_spec_t[:, : self.N]
        qd = X_spec_t[:, self.N : ]
        qdd = Xd_spec_t[:, self.N : ]
        return q, qd, qdd, t
    
    def compute_u_matrix(self, q, qd, qdd, num_threads=1):
        """
        Computes the torques for the given position, velocity, and acceleration profiles.
        Args:p
            - q (np.ndarray): (len(t), N)
            - qd (np.ndarray): (len(t), N)
            - qdd (np.ndarray): (len(t), N)
            - num_threads (int): number of threads to use in the computation
        Returns:
            - u (np.ndarray): (len(t), N)
        """
        u = compute_u_matrix_static(q, qd, qdd, self.model, num_threads)
        return u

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

    # def compute_along_s(self, dt, sol):
    #     """
    #     Computes various metrics along the s_span for given trajectories.
    #     Args:
    #         - dt (float): Time step to use for the Riemann sum.
    #         - sol (np.ndarray): Solution array containing the trajectories.
    #     Returns:
    #         - tuple: A tuple containing the following elements:
    #             - action_functional_vec (np.ndarray): Array of action functional values for each trajectory.
    #             - vel_dif_vec (np.ndarray): Array of velocity differences for each trajectory.
    #             - accel_dif_vec (np.ndarray): Array of acceleration differences for each trajectory.
    #             - norm_dps_values_ds_vec (np.ndarray): Array of norms of d_ps_values_ds for each trajectory.
    #             - u_sq_vec (np.ndarray): Array of squared control inputs for each trajectory.
    #             - real_s_span (np.ndarray): The real s_span corresponding to the number of trajectories.
    #             - Q_mat (np.ndarray): Matrix of q values for each trajectory.
    #             - Qd_mat (np.ndarray): Matrix of qd values for each trajectory.
    #             - Qdd_mat (np.ndarray): Matrix of qdd values for each trajectory.
    #             - U_mat (np.ndarray): Matrix of control inputs for each trajectory.
    #     """
        
    #     # """
    #     # Args:
    #     #     dt: float: time step to use for the riemman sum
    #     # """
    #     # computes cout / actoin_function / vel_dif along s_span
    #     # ipdb.set_trace()
    #     num_trajectories = sol.shape[0]
    #     s_span = self.s_span
    #     real_s_span = s_span[ : num_trajectories]

    #     action_functional_vec = np.zeros(num_trajectories)
    #     vel_dif_vec = np.zeros(num_trajectories)
    #     accel_dif_vec = np.zeros(num_trajectories)
    #     norm_dps_values_ds_vec = np.zeros(num_trajectories)
    #     u_sq_vec = np.zeros(num_trajectories)
        

    #     num_points = int((2 / dt) + 1)
    #     t = np.linspace(-1, 1, num_points)

    #     Q_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
    #     Qd_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
    #     Qdd_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
    #     U_mat = np.zeros(shape=(num_trajectories, num_points, self.N))

    #     for ii in range(num_trajectories):
    #         # print(f"{ii} /  {len(real_s_span)}")
    #         ps_values = sol[ii, :]
    #         Xi = self.encode(ps_values)
    #         dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
    #         ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')
    #         Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)

    #         # ------------------------------------------------------------ #
    #         # NOTE: # NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:
    #         # I commented this line because we didn't need this value
    #         # for post processing and it was taking too much computation
    #         # time
            
    #         action_functional_vec[ii] = self.get_action_functional(Xi, dXi)

    #         # NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:
    #         # ------------------------------------------------------------ #

    #         vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
    #         accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
    #         d_ps_values_ds = self.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf)

    #         # n_elems = d_ps_values_ds.size
    #         # norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds) / n_elems
    #         norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds, ord=np.inf)

    #         q, qd, qdd = self.get_q_qd_qdd(ps_values, t)
    #         Q_mat[ii, :, :] = q
    #         Qd_mat[ii, :, :] = qd
    #         Qdd_mat[ii, :, :] = qdd
    #         u_sq_U_mat = self.compute_u_sq(q, qd, qdd, dt)
    #         u_sq_vec[ii] = u_sq_U_mat[0]
    #         # ipdb.set_trace()
    #         U_mat[ii, :, :] = u_sq_U_mat[1].reshape(-1, self.N)

    #     return action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
    #            u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat


    def compute_along_s(self, dt, sol):
        """
        Computes various metrics along the s_span for given trajectories.
        Args:
            - dt (float): Time step to use for the Riemann sum.
            - sol (np.ndarray): Solution array containing the trajectories.
        Returns:
            - tuple: A tuple containing the following elements:
                - action_functional_vec (np.ndarray): Array of action functional values for each trajectory.
                - vel_dif_vec (np.ndarray): Array of velocity differences for each trajectory.
                - accel_dif_vec (np.ndarray): Array of acceleration differences for each trajectory.
                - norm_dps_values_ds_vec (np.ndarray): Array of norms of d_ps_values_ds for each trajectory.
                - u_sq_vec (np.ndarray): Array of squared control inputs for each trajectory.
                - real_s_span (np.ndarray): The real s_span corresponding to the number of trajectories.
                - Q_mat (np.ndarray): Matrix of q values for each trajectory.
                - Qd_mat (np.ndarray): Matrix of qd values for each trajectory.
                - Qdd_mat (np.ndarray): Matrix of qdd values for each trajectory.
                - U_mat (np.ndarray): Matrix of control inputs for each trajectory.
        """
        
        # """
        # Args:
        #     dt: float: time step to use for the riemman sum
        # """
        # computes cout / actoin_function / vel_dif along s_span
        # ipdb.set_trace()
        print(f"WE HAVE ENTERED COMPUTE_ALONG_S")
        num_trajectories = sol.shape[0]
        s_span = self.s_span
        real_s_span = s_span[ : num_trajectories]

        action_functional_vec = np.zeros(num_trajectories)
        barrier_vec = np.zeros(num_trajectories)
        action_functional_with_barrier_vec = np.zeros(num_trajectories)
        vel_dif_vec = np.zeros(num_trajectories)
        accel_dif_vec = np.zeros(num_trajectories)
        norm_dps_values_ds_vec = np.zeros(num_trajectories)
        u_sq_vec = np.zeros(num_trajectories)
        

        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        Q_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
        Qd_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
        Qdd_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
        U_mat = np.zeros(shape=(num_trajectories, num_points, self.N))
        interior_nodes = self.p -1
        n_states = 2 * self.N
        n_states_flat = interior_nodes * n_states 
        ps_values_states_all = sol[:,:n_states_flat]
        ps_values_mu_all = sol[:, n_states_flat:]
        for ii in range(num_trajectories):
            # print(f"{ii} /  {len(real_s_span)}")
            
            
            
            

            

            #ipdb.set_trace()
            
            # ps_values = sol[ii, :]
            ps_values_states_only = ps_values_states_all[ii,:]
            ps_values_mu_only = ps_values_mu_all[ii,:]
            Xi = self.encode(ps_values_states_only)
            dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
            ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')
            Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values_states_only)
            mu_e, dmu_e, ddmu_e, mu0_dmu0_ddmu0, muf_dmuf_ddmuf = self.get_mu_dmu_ddmu_evol(ps_values_mu_only.reshape(-1,1))
            
            # ------------------------------------------------------------ #
            # NOTE: # NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:
            # I commented this line because we didn't need this value
            # for post processing and it was taking too much computation
            # time
            
            # action_functional_vec[ii] = self.get_action_functional(Xi, dXi)
            print(f"ABOUT TO ENTER ACT FUNC WITH ALM")
            action_functional_vec[ii], barrier_vec[ii], action_functional_with_barrier_vec[ii] = self.get_action_functional_with_ALM(ps_values_states_only,ps_values_mu_only, dt)
            print(f"WE OUTTA THE ACT FUNC")
            # NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:
            # ------------------------------------------------------------ #
            print(f"compute_joint_vel_dif")
            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
            print(f"compute_joint_vel_dif_FINISHED")

            print(f"The shape of dXi_e is:",dXi_e.shape)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
            print(f"compute_d_ps_values_ds")
            d_ps_values_ds = self.compute_d_ps_values_ds(Xi_e, mu_e,dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf)
            print(f"compute_d_ps_values_FINISHED")

            # n_elems = d_ps_values_ds.size
            # norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds) / n_elems
            norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds, ord=np.inf)

            q, qd, qdd = self.get_q_qd_qdd(ps_values_states_only, t)
            Q_mat[ii, :, :] = q
            Qd_mat[ii, :, :] = qd
            Qdd_mat[ii, :, :] = qdd
            u_sq_U_mat = self.compute_u_sq(q, qd, qdd, dt)
            u_sq_vec[ii] = u_sq_U_mat[0]
            # ipdb.set_trace()
            U_mat[ii, :, :] = u_sq_U_mat[1].reshape(-1, self.N)

        # return action_functional_vec, barrier_vec, action_functional_with_barrier_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
        #        u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat
        return action_functional_vec,barrier_vec,action_functional_with_barrier_vec,vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
               u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat
    def compute_along_s_doubleint(self, dt, sol):
        """
        Computes various metrics along the s parameter for a double integrator system.

        Args:
            - dt (float): Time step size.
            - sol (ndarray): Solution array containing the trajectories.

        Returns:
            - tuple: A tuple containing the following elements:
                - vel_dif_vec (ndarray): Vector of velocity differences for each trajectory.
                - accel_dif_vec (ndarray): Vector of acceleration differences for each trajectory.
                - norm_dps_values_ds_vec (ndarray): Vector of the infinity norm of the derivative of ps values with respect to s.
                - u_sq_vec (ndarray): Vector of squared control inputs for each trajectory.
                - real_s_span (ndarray): The real span of the s parameter for the given trajectories.
        """
        # TODO: Merge with compute_along_s_spiral
        num_trajectories = sol.shape[0]
        vel_dif_vec = np.zeros(num_trajectories)
        accel_dif_vec = np.zeros(num_trajectories)
        norm_dps_values_ds_vec = np.zeros(num_trajectories)
        u_sq_vec = np.zeros(num_trajectories)
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)
        s_span = self.s_span
        real_s_span = s_span[ : num_trajectories]

        for ii in range(num_trajectories):
            ps_values = sol[ii, :]
            Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)
            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
            d_ps_values_ds = self.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_eX0_dX0_ddX0, Xf_dXf_ddXf)
            norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds, ord=np.inf)
            q, qd, qdd = self.get_q_qd_qdd(ps_values, t)
            u_sq_vec[ii] = compute_u_sq_doubleint(qdd, dt)

        return vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, u_sq_vec, real_s_span
    
    def compute_along_s_spiral(self, dt, sol, A, B):
        """
        Computes various metrics along a spiral trajectory.
        Args:
            - dt (float): Time step for the computation.
            - sol (ndarray): Solution array containing the trajectories.
            - A (ndarray): Matrix A used in the computation of u_sq.
            - B (ndarray): Matrix B used in the computation of u_sq.
        Returns:
            - tuple: A tuple containing the following elements:
                - vel_dif_vec (ndarray): Vector of velocity differences for each trajectory.
                - accel_dif_vec (ndarray): Vector of acceleration differences for each trajectory.
                - norm_dps_values_ds_vec (ndarray): Vector of norms of the derivative of ps values with respect to s.
                - u_sq_vec (ndarray): Vector of computed u_sq values for each trajectory.
                - real_s_span (ndarray): The actual span of s values for the trajectories.
        """
        # TODO: Merge with compute_along_s_spiral
        num_trajectories = sol.shape[0]
        vel_dif_vec = np.zeros(num_trajectories)
        accel_dif_vec = np.zeros(num_trajectories)
        norm_dps_values_ds_vec = np.zeros(num_trajectories)
        u_sq_vec = np.zeros(num_trajectories)
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)
        s_span = self.s_span
        real_s_span = s_span[ : num_trajectories]

        for ii in range(num_trajectories):
            ps_values = sol[ii, :]
            Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)
            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
            d_ps_values_ds = self.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf)
            norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds, ord=np.fin)
            q, qd, qdd = self.get_q_qd_qdd(ps_values, t)
            
            u_sq_vec[ii] = compute_u_sq_spiral(q, qd, qdd, dt, A, B)

        return vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, u_sq_vec, real_s_span   

    def compute_ini_fin_quantities(self, dt, sol):
        """
        Compute initial and final quantities for the given solution.
        This function calculates various quantities at the initial and final points of the solution `sol`.
        It computes the action functional, velocity difference, acceleration difference, norm of the 
        derivative of the phase space values, and the squared control input. Additionally, it computes 
        the joint positions, velocities, and accelerations over a time grid.
        Args:
            - dt (float): Time step size.
            - sol (numpy.ndarray): Solution array with shape (num_points, N).
        Returns:
            - tuple: A tuple containing the following elements:
                - action_functional_vec (numpy.ndarray): Array of action functional values at initial and final points.
                - vel_dif_vec (numpy.ndarray): Array of velocity differences at initial and final points.
                - accel_dif_vec (numpy.ndarray): Array of acceleration differences at initial and final points.
                - norm_ps_values_ds_vec (numpy.ndarray): Array of norms of the derivative of phase space values at initial and final points.
                - u_sq_vec (numpy.ndarray): Array of squared control input values at initial and final points.
                - Q_mat (numpy.ndarray): Matrix of joint positions over the time grid.
                - Qd_mat (numpy.ndarray): Matrix of joint velocities over the time grid.
                - Qdd_mat (numpy.ndarray): Matrix of joint accelerations over the time grid.
                - t (numpy.ndarray): Time grid array.
        """
        # TODO: Merge this function with compute_along_s
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        action_functional_vec = np.zeros(shape=(2))
        vel_dif_vec = np.zeros(shape=(2))
        accel_dif_vec = np.zeros(shape=(2))
        norm_ps_values_ds_vec = np.zeros(shape=(2))
        u_sq_vec = np.zeros(shape=(2))

        Q_mat = np.zeros(shape=(2, num_points, self.N))
        Qd_mat = np.zeros(shape=(2, num_points, self.N))
        Qdd_mat = np.zeros(shape=(2, num_points, self.N))
        

        for ii in range(2):
            idx = 0 if ii == 0 else -1

            ps_values = sol[idx, :].reshape(-1, 1)
            Xi = self.encode(ps_values)
            dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
            ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')            
            Xi_e, dXi_e, ddXi_e, X0_dX0_ddX0, Xf_dXf_ddXf = self.get_Xi_dXi_ddXi_evol(ps_values)

            action_functional_vec[ii] = self.get_action_functional(Xi, dXi)
            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
            norm_ps_values_ds_vec[ii] = np.linalg.norm(self.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_eX0_dX0_ddX0, Xf_dXf_ddXf))

            q, qd, qdd = self.get_q_qd_qdd(ps_values, t)
            Q_mat[ii, :, :] = q
            Qd_mat[ii, :, :] = qd
            Qdd_mat[ii, :, :] = qdd
            u_sq_vec[ii], _= self.compute_u_sq(q, qd, qdd, dt)

        res = action_functional_vec, vel_dif_vec, accel_dif_vec, \
            norm_ps_values_ds_vec, u_sq_vec, Q_mat, Qd_mat, Qdd_mat, t
        return res

    def get_q_traj_ini_fin(self, sol):
        """
        Computes the initial and final trajectory matrices from the solution matrix.

        Args:
            - sol (numpy.ndarray): A 2D array where each row represents a solution vector at a specific time.

        Returns:
            - tuple: A tuple containing two 2D numpy arrays:
                - q_traj_ini (numpy.ndarray): The initial trajectory matrix of shape (p + 1, N).
                - q_traj_end (numpy.ndarray): The final trajectory matrix of shape (p + 1, N).
        """
        q_traj_ini = np.zeros(shape=(self.p + 1, self.N))
        q_traj_end = np.zeros(shape=(self.p + 1, self.N))
        Q_mat = np.zeros(shape=(2, self.p + 1, self.N))
        n_states = 2 * self.N
            
            
        interior_nodes = self.p -1
        n_states_flat = interior_nodes * n_states 
        
        
        print(type(sol))
        print(sol.shape)
        print("interior_nodes:", interior_nodes)
        print("n_states:", n_states)
        print("n_states_flat:", n_states_flat)
        
        sol_states=sol[:, :n_states_flat]
        
        for ii in range(2):
            idx = 0 if ii == 0 else -1
            ps_values = sol_states[idx, :].reshape(-1, 1)

            Xi = self.encode(ps_values)
            # np.flip so that the first row corresponds to the initial time
            Q_mat[ii, :, :] = np.flip(Xi[:, : self.N], axis=0)

        q_traj_ini = np.squeeze(Q_mat[0, :, :])
        q_traj_end = np.squeeze(Q_mat[1, :, :])

        return q_traj_ini, q_traj_end