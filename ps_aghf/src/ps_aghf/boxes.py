from ps_aghf.utils import load_csv_obs_scenario

import numpy as np

class Boxes():
    def __init__(self, obstacle_centers, obstacle_dimensions, obstacle_rotations, 
                 n_obs, q_start, q_goal):
        self.obstacle_centers = obstacle_centers
        self.obstacle_dimensions = obstacle_dimensions
        self.obstacle_rotations = obstacle_rotations
        self.n_obs = n_obs
        self.q_start = q_start
        self.q_goal = q_goal

        
    @classmethod
    def from_fp(cls, fp_scene):
        q_start, q_goal, obstacle_centers, obstacle_dimensions, \
            obstacle_rotations, n_obs = load_csv_obs_scenario(fp_scene)        
        return cls(obstacle_centers, obstacle_dimensions, obstacle_rotations,
                   n_obs, q_start, q_goal)
    
    def get_cpp_format(self, name_member):
        if not hasattr(self, name_member):
            raise(f"You tried to access an invalid member: {name_member} in Boxes.")
        val = getattr(self, name_member)
        res = []
        for ii in range(self.n_obs):
            res.append( np.array(val[ii]).reshape(-1, 1).astype(dtype=np.double, order='F'))
        return res