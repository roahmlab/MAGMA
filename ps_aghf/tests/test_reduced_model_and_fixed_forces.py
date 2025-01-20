import ipdb
import numpy as np
import os
from scipy.io import loadmat
import unittest

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
import pinocchio as pin

"""
NOTE: To my future self about where are the matlab scripts that generated the mat files.
    They are in the matlab folder.
    : gen_RHS_double_pendulum_phase1.m
"""
class TestAghfDoublePendulum_Phase1(unittest.TestCase):
    def setUp(self):
        
        base_dir = os.path.join(os.path.dirname(__file__), "..")
        self.fp_urdf = os.path.join(base_dir, "urdfs/kinova_waiter/kinova_grasp_og_altered_obj.urdf")
        # import ipdb; ipdb.set_trace()
        self.N = 7
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')
        self.test_k = 10000
        self.scaling_val = 1
        self.fixed_end_joint_force_mode = 1

        # NOTE: generate faux D and D2
        self.D = np.zeros(shape=(3, 3)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(3, 3)).astype(dtype=np.double, order='F')

    
    def test_constructor_initialization(self):
        k = self.test_k
        # ipdb.set_trace()
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, scaling_val=self.scaling_val, fixed_end_joint_force_mode=self.fixed_end_joint_force_mode, use_jacobian=False)
        # ipdb.set_trace()
        
        print("##################################################")
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, k, self.j_type, self.D, self.D2, use_jacobian=False)
            
    def test_rnea_computation(self):
        # Test to see if force model (with fake revolute joint at end effector) and regular model give the same results for the first model.nv - 1 joints that they share in common
        
        model_end_joint_forces = pin.buildModelFromUrdf(self.fp_urdf)
        data_force = model_end_joint_forces.createData()
        
        # import ipdb; ipdb.set_trace()
        jointsToLockIDs = [model_end_joint_forces.nv]
        initialJointConfig = np.zeros((model_end_joint_forces.nv, 1))
        model = pin.buildReducedModel(model_end_joint_forces, jointsToLockIDs, initialJointConfig)
        data = model.createData()
        
        num_tests = 1000
        
        u = np.zeros((num_tests, model.nv))
        u_force = np.zeros((num_tests, model_end_joint_forces.nv))
        
        for i in range(num_tests):
            q = 10*np.random.rand(model.nv)
            qd = 10*np.random.rand(model.nv)
            qdd = 10*np.random.rand(model.nv)
            
            q_force = np.append(q, np.zeros(1))
            qd_force = np.append(qd, np.zeros(1))
            qdd_force = np.append(qdd, np.zeros(1))
            
            u_force[i,:] = pin.rnea(model_end_joint_forces, data_force, q_force, qd_force, qdd_force)
            u[i,:] = pin.rnea(model, data, q, qd, qdd)
      
        np.testing.assert_allclose(u_force[:,:7], u)

 
        

if __name__ == "__main__":
    unittest.main()