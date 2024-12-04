from .constants import MINIMUM_S_SPAN
from .cheb import Cheb

from dataclasses import fields
from itertools import product
import numpy as np


class ParameterSetBase(Cheb):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, 
                 ns_points, j_type, fp_urdf, IC_type = None, q_traj=None, scenario_name=None):
        
        """
        Input:
        -----
        q_traj: (n_times_interp, N): initial trajectory in the joint space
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
        
        # Generate initial trajectory(line)
        if (self.IC_type is None):
            self.init_ps_values = self.generate_ps_traj_line()
        elif self.IC_type == 'low_acc':
            self.init_ps_values = self.generate_ps_traj_min_accel_v2()
            print('LP solved for initial acceleration initial condition')
        else:
            raise ValueError(f"IC_type: {self.IC_type} not recognized")
        
        #compute s_span    
        self.s_span = self._compute_s_span()

        # update init_ps_values to match q_traj
        if q_traj is not None:
            self.q_traj = q_traj
            self.init_ps_values = self.generate_ps_traj_from_q_traj(q_traj)
            self.validate_initial_trajectory()

    
    def __str__(self):
        return self.generate_info_string()
    
    def validate_initial_trajectory(self):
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
        result: ResultBase: instance of ResultBase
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
        s_span = np.logspace(np.log10(MINIMUM_S_SPAN), np.log10(self.s_max), num=self.ns_points)
        return np.concatenate( ([0], s_span ) )
    
    def generate_info_string(self):
        info_list = []
        for field in fields(self):
            field_name = field.name
            field_value = getattr(self, field_name)
            info_list.append(f"{field_name}: {field_value}")
        return ", ".join(info_list)

class ParameterSetActivatedState(ParameterSetBase):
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
        Input:
        -----
        obs_mat: np.array: (4, num_obstacles) where each column is [x, y, z, r] 
            (center and radius of the sphere)
        
        """
        super().__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, 
                         max_steps, ns_points, j_type, fp_urdf, q_traj=q_traj)
        self.c_cons = c_cons
        self.k_cons = k_cons
        self.obs_mat = obs_mat
        self.scenario_name = scenario_name
    
    def __str__(self):
        return "ParameterSetActivatedSimpleSphere"

def generate_parameter_sets(p_v, s_max_v, k_v, abs_tol_v, rel_tol_v, run_name, method_name, 
                            max_steps, ns_points, N, j_type, fp_urdf, X0, Xf, 
                            class_cons=ParameterSetBase, IC_type = None, x_max_lower=None, 
                            x_max_upper=None, c_cons_v=None, k_cons_v=None, obs_mat=None, 
                            q_traj=None, scenario_name=None):
    
    """
    c_cons_v:  List[float]
    k_cons_v: List[float], if k_cons_v == [None], then k_cons takes the value of k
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
    else:
        raise("Class: ", class_cons, " is not supported")
    
    return parameter_sets