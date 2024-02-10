import unittest
import numpy as np

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

class TestAghfDoublePendulum(unittest.TestCase):
    def setUp(self):
        self.a = 1

class TestAghfDoublePendulumWithBarrier(unittest.TestCase):
    def setUp(self):
        pass

class TestAghfKinova(unittest.TestCase):
    def setUp(self):
        pass

class TestAghfKinovaWithBarrier(unittest.TestCase):
    def setUp(self):
        pass

"""
Will run the following for Double Pendulum and Kinova with and without Obstacles
    update_L: Updates L_store with the value of the lagrangian.
        TEST: Compare with the matlab implementation that uses pinocchio
        TEST: Compare with the matlab implementation that uses symbolic expressions

    integrand_action_functional: Computes the lagrangian for any t
        TEST:  Compare with the matlab implementation that uses pinocchio

    rhs_pde: 
        TEST: Compare with the matlab implementation that uses pinocchio
        TEST: Compare with the matlab implementation that uses symbolic expressions    
"""