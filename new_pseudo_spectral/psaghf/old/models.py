from dataclasses import dataclass
from dataclasses import fields
from dataclasses import field
from itertools import product
import numpy as np
import os
from scipy.io import loadmat

from .init_traj import generate_line_ic
from .cheb import get_chebnodes_Ds
from .init_traj import generate_ic_from_q_traj


@dataclass
class ParameterSetBase:
    name: str
    p: int
    s_max: float
    k: float
    abs_tol: float
    rel_tol: float
    method_name: str
    max_steps: int
    ns_points: int
    N: int
    j_type: np.ndarray
    fp_urdf: str
    X0: np.ndarray
    Xf: np.ndarray
    aps: np.ndarray = None
    chebnodes: np.ndarray = None
    D: np.ndarray = None
    D2: np.ndarray = None
    s_span: np.ndarray = None

    def update_chebnodes_D_D2(self):
        chebnodes, D, D2 = get_chebnodes_Ds(self.p)
        self.chebnodes = chebnodes
        self.D = D
        self.D2 = D2

    def update_aps_line(self):
        # Generates a line between X0 and Xf
        init_aps, init_aps_stacked = generate_line_ic(self.p, self.N, self.X0, self.Xf, self.D)
        self.aps = init_aps

    def update_s_span(self):
        s_span = np.logspace(np.log10(1e-6), np.log10(self.s_max), num=self.ns_points)
        self.s_span = np.concatenate( ([0], s_span ) )

    def update_for_line(self):
        self.update_s_span()
        self.update_chebnodes_D_D2()
        self.update_aps_line()

    def generate_info_string(self):
        info_list = []
        for field in fields(self):
            field_name = field.name
            field_value = getattr(self, field_name)
            info_list.append(f"{field_name}: {field_value}")
        return ", ".join(info_list)

@dataclass
class ParamaterSetWorld(ParameterSetBase):
    fp_world: str = None
    fp_trail: str = None
    data_world: np.ndarray = None
    data_trail: np.ndarray = None
    obstacles: np.ndarray = None
    num_obstacles: int = None
    obs_tau: float = None
    
    def load_data_mat(self):
        self.data_world = loadmat(self.fp_world)
        self.data_trail = loadmat(self.fp_trail)

    def update_bcs_from_mat(self):
        # update X0 with world/trial
        # update Xf with world/trial
        q_start = self.data_trail['q'][0, :].reshape(self.N, 1)
        qd_start = self.data_trail['q_d'][0, :].reshape(self.N, 1)
        q_end = self.data_trail['q'][-1, :].reshape(self.N, 1)
        qd_end = self.data_trail['q_d'][-1, :].reshape(self.N, 1)
        self.X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        self.Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

    def update_aps_from_trail(self):
        q_armour = self.data_trail['q']
        _, _, aps, _, _ = generate_ic_from_q_traj(q_armour, self.chebnodes, self.D)
        self.aps = aps
    
    def update_from_mat(self):
        self.update_s_span()
        self.load_data_mat()
        self.update_chebnodes_D_D2()
        self.update_bcs_from_mat()
        self.update_aps_from_trail()

    def extract_obstacles(self, num_obstacles):
        """
        None means extract all obstacles.
        NOTE: expe.py has the same function. We plan to deprecate expe.py completely.
        """
        obstacles_array = self.data_world['obstacles_array']
        obstacles = np.zeros((obstacles_array.shape[1], 4))
        for i in range(obstacles_array.shape[1]):
            obstacles[i, :3] = obstacles_array[0, i][:, 0] # center
            # choose the smallest generator as radius    
            obstacles[i, -1] = np.min(np.diag(obstacles_array[0, i][:, 1:]))
        
        if num_obstacles is None:
            return obstacles
        elif (num_obstacles <= obstacles_array.shape[1]):
            return obstacles[ : num_obstacles, :]
        else:
            return obstacles
        
    def update_obstacles(self, num_obstacles=-1, obs_tau=None):
        if (num_obstacles is not None) and (obs_tau is not None):
            self.obs_tau = obs_tau
            self.num_obstacles = num_obstacles
            obstacles = self.extract_obstacles(self.data_world, None) # extract all obstacles

            if self.num_obstacles == -1:
                self.obstacles = obstacles # all obstacles
            else:
                self.obstacles = obstacles[ : num_obstacles, :]

@dataclass
class ResultBase:
    sol: np.ndarray
    t_solve: float
    timeout: float
    type_result: str # SUCCESS, TIMEOUT, CVODE_ERROR, OTHER

    def update_from_parameter_set(self, pset: ParameterSetBase):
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
        self.aps = pset.aps
        self.chebnodes = pset.chebnodes
        self.D = pset.D
        self.D2 = pset.D2
        self.s_span = pset.s_span

        if hasattr(pset, "fp_world"):
            self.fp_world = pset.fp_world
            self.fp_trail = pset.fp_trail
            self.data_world = pset.data_world
            self.data_trail = pset.data_trail
            self.obstacles = pset.obstacles
            self.num_obstacles = pset.num_obstacles
            self.obs_tau = pset.obs_tau
        
    def generate_uniquename(self):

        data_include_base = ["name", "p", "s_max", "k", "abs_tol", "rel_tol", "method_name", "N",
                             "t_solve"]
        # data_include_extra = ["fp_urdf"]
        # data_include_obs = ["fp_world", "num_obstacles", "obs_tau"]

        elems = []
        for attr_name in data_include_base:
            str_val = f"{attr_name}={getattr(self, attr_name)}"
            elems.append(str_val)
        
        fn_urdf = os.path.basename(self.fp_urdf)
        elems.append(f"fn_urdf={fn_urdf}")

        if hasattr(self, "fp_world"):
            fn_world = os.path.basename(self.fp_world)
            elems.append(f"fn_world={fn_world}")
            elems.append(f"num_obstacles={self.num_obstacles}")
            elems.append(f"obs_tau={self.obs_tau}")

        uniquename = "-".join(elems)

        return uniquename

# Not sure if this should be part of a class
def generate_parameter_sets(N_v, s_max_v, k_v, abs_tol_v, rel_tol_v, run_name, method_name, max_steps,
                            ns_points, N, j_type, fp_urdf, X0, Xf, fp_world=None, fp_trail=None, 
                            class_cons=ParameterSetBase, obs_tau=None, num_obstacles=None):
    parameter_sets = []
    for p, s_max, k, abs_tol, rel_tol in product(N_v, s_max_v, k_v, abs_tol_v, rel_tol_v):
        if (fp_world is None) and (fp_trail is None):
            curr_param_set = class_cons(name=run_name, p=p, s_max=s_max, k=k, abs_tol=abs_tol, 
                                        rel_tol=rel_tol, method_name=method_name, max_steps=max_steps,
                                        ns_points=ns_points, N=N, j_type=j_type, fp_urdf=fp_urdf,
                                        X0=X0, Xf=Xf)
            curr_param_set.update_for_line()
            parameter_sets.append(curr_param_set)
        else:
            curr_param_set = class_cons(name=run_name, p=p, s_max=s_max, k=k, abs_tol=abs_tol, 
                                        rel_tol=rel_tol, method_name=method_name, max_steps=max_steps,
                                        ns_points=ns_points, N=N, j_type=j_type, fp_urdf=fp_urdf,
                                        X0=X0, Xf=Xf, fp_world=fp_world, fp_trail=fp_trail)
            if (obs_tau is not None) and (num_obstacles is not None):
                curr_param_set.update_obstacles(num_obstacles, obs_tau)
            parameter_sets.append(curr_param_set)
    return parameter_sets


# name: str
# p: int
# s_max: float
# k: float
# abs_tol: float
# rel_tol: float
# method_name: str
# max_steps: int
# ns_points: int
# N: int
# j_type: np.ndarray
# fp_urdf: str
# X0: np.ndarray
# Xf: np.ndarray

# ------------------------
# fp_world: str = None
# fp_trail: str = None
# data_world: np.ndarray = None
# data_trail: np.ndarray = None
# obstacles: np.ndarray = None
# num_obstacles: int = None
# obs_tau: float = None