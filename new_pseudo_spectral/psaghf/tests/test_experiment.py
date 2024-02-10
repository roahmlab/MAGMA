import unittest
import numpy as np

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.experiment import Experiment

class TestExperiment(unittest.TestCase):
    def setUp(self):
        pass

class TestExperimentWithObstacles(unittest.TestCase):
    def setUp(self):
        pass

"""
    run_single:
        TEST:
            make sure that ps_values and d_ps_values_dt match
            make sure each solution along s(each trajectory) satifies BCs
    run_sequential:
        TEST: idem as run_single and make sure that each result matches the ParameterSetBase
    run_parallel:
        TEST: idem as run sequential
    store_experiment:
        Make sure that the stored experiment is the same as the object before storing.
"""