from .cheb import Cheb
import numpy as np
from dataclasses import fields
import os
from scipy.io import loadmat
from .constants import MINIMUM_S_SPAN

# generate_parameter_sets

class ParameterSetBase(Cheb):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, ns_points,
                 j_type, fp_urdf):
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

        # Generate initial trajectory(line)
        self.init_ps_values = self.generate_ps_traj_line()
        self.s_span = self._compute_s_span()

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
    
class ParameterSetWorld(ParameterSetBase):
    def __init__(self, p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, ns_points,
                 j_type, fp_urdf, fp_world, fp_trail, num_obstacles, obs_tau):
        """
        fp_world: str: file path to a world(.mat file that contains the obstacles)
        fp_trail: str: file path to a trail(.mat file that contains the obstacles)
        num_obstacles: int: number of obstacles. -1 means all obstacles.
        obs_tau: float: tau for the barrier function
        """
        super.__init__(p, N, X0, Xf, name, s_max, k, abs_tol, rel_tol, method_name, max_steps, ns_points,
                 j_type, fp_urdf)
        self.fp_world = fp_world
        self.fp_trail = fp_trail
        self.num_obstacles = num_obstacles
        self.obs_tau = obs_tau
        # filled when constructed
        self.data_world = loadmat(self.fp_world)
        self.data_trail = loadmat(self.fp_trail)

        # updates X0, Xf using the initial and final condition of the trail
        self._update_bcs_from_mat()

        # update init_ps_values with an interpolation based on the stored trajectory in fp_trail
        self.init_ps_values = self.generate_ps_traj_from_q_traj(self.data_trail['q'])

        # extract obstacles
        self.obstacles = self._extract_obstacles()

    def _extract_obstacles(self):
        """
        -1: means extract all obstacles.
        """
        obstacles_array = self.data_world['obstacles_array']
        obstacles = np.zeros((obstacles_array.shape[1], 4))
        for i in range(obstacles_array.shape[1]):
            obstacles[i, : 3] = obstacles_array[0, i][:, 0] # center
            # choose the smallest generator as radius    
            obstacles[i, -1] = np.min(np.diag(obstacles_array[0, i][:, 1:]))
        
        if self.num_obstacles == - 1:
            return obstacles
        elif (self.num_obstacles <= obstacles_array.shape[1]):
            return obstacles[ : self.num_obstacles, :]
        elif self.num_obstacles == 0:
            return None
        else:
            return obstacles

    def _update_bcs_from_mat(self):
        # update X0 with world/trial
        # update Xf with world/trial
        q_start = self.data_trail['q'][0, :].reshape(self.N, 1)
        qd_start = self.data_trail['q_d'][0, :].reshape(self.N, 1)
        q_end = self.data_trail['q'][-1, :].reshape(self.N, 1)
        qd_end = self.data_trail['q_d'][-1, :].reshape(self.N, 1)
        self.X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        self.Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')