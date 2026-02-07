from ps_aghf.utils import load_csv_obs_scenario

import ipdb
import numpy as np


class Boxes():
    def __init__(self, obstacle_centers, obstacle_dimensions, obstacle_rotations, 
                 n_obs, q_start, q_goal, buffer_radius=0.0):
        self.obstacle_centers = obstacle_centers
        self.obstacle_dimensions = obstacle_dimensions
        self.obstacle_rotations = obstacle_rotations
        self.n_obs = n_obs
        self.q_start = q_start
        self.q_goal = q_goal
        self.buffer_radius = buffer_radius
        # ipdb.set_trace()
        
    @classmethod
    def from_fp(cls, fp_scene, buffer_radius=0.0):
        q_start, q_goal, obstacle_centers, obstacle_dimensions, \
            obstacle_rotations, n_obs = load_csv_obs_scenario(fp_scene)        
        return cls(obstacle_centers, obstacle_dimensions, obstacle_rotations,
                   n_obs, q_start, q_goal, buffer_radius)
    
    def get_cpp_format(self, name_member):
        if not hasattr(self, name_member):
            raise(f"You tried to access an invalid member: {name_member} in Boxes.")
        if name_member == "buffer_radius":
            raise("buffer radius doesn't have a c++ format!")
        val = getattr(self, name_member)
        res = []
        for ii in range(self.n_obs):
            res.append( np.array(val[ii]).reshape(-1, 1).astype(dtype=np.double, order='F'))
        return res
    
    def get_sphere_over_approximation(self):
        arr_obstacle_dims = np.array(self.obstacle_dimensions)
        arr_obstacle_centers = np.array(self.obstacle_centers)
        sphere_radius = np.sqrt(np.sum( (arr_obstacle_dims / 2) ** 2, 1)) + self.buffer_radius
        sphere_radius = sphere_radius.reshape(-1, 1)
        obs_mat = np.hstack((arr_obstacle_centers, sphere_radius)).astype(dtype=np.double, order='F')
        return obs_mat