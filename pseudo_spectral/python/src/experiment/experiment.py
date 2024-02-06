from concurrent.futures import TimeoutError
from dataclasses import dataclass
from dataclasses import field
from datetime import datetime
import ipdb
import numpy as np
import os
from pebble import ProcessPool
from scikits.odes.odeint import odeint
import time
from typing import List
from typing import TypedDict

import aghf.aghf_pybind as aghf_pybind
from aghf.pde import right_hand_side_scikits
from experiment.models import ParameterSetBase
from experiment.models import ParamaterSetWorld
from experiment.models import ResultBase
from utils.extra import save_to_pickle

"""
Different kinds of experiments:
    - Choose a single parameter set and run it without storing.
    - Idem but with storing.
    - Choose multiple parameter sets(a list of them) and run them in parallel.
    - Choose multiple parameter sets(a list of them) and run them sequentially.
Concrete experiments:
    - Grid Search on 4-link pendulum. (both sequentially and in parallel)
    - Grid search on all worlds given a parameter set.
Functionality:
    - Timeout
    - Storing
    - Progress (and estimate to end) .
    - Do a test run and verify the results.
"""

# Move elsewhere 
class CustomError(Exception):
    def __init__(self, message):
        self.message = message

@dataclass
class Experiment:
    """
    All of this for pseudo-spectral experiments.
    """

    parameter_sets: List[ParameterSetBase]
    created_at: str = field(default_factory=lambda: datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    timeout: float = None
    rhs_extra_args: dict = None
    set_obstacles: bool = False
    folder_store: str = None

    def store_experiment(self, result):
        # result might be a dictionary or a list of dictionaries
        #   it is a list of dictionaries when we are running multiple trials per parameter set
        #   else it is just a dictionary

        if self.folder_store is None:
            return
        else:
            if isinstance(result, list):
                unique_name = result[0].generate_uniquename() + ".pkl"
            else:
                unique_name = result.generate_uniquename() + ".pkl"

            fp_file = os.path.join(self.folder_store, unique_name)
            # ipdb.set_trace()
            save_to_pickle(result, fp_file)

    def create_callback_mp(self, pset):
        def task_done(future):
            try:
                result = future.result()
            except TimeoutError as error:
                print("Timeout was triggered")
                result = ResultBase(sol=[], t_solve=self.timeout, timeout=self.timeout, type_result="TIMEOUT")
                result.update_from_parameter_set(pset)
            except Exception as error:
                print("Uncaught exception when trying to access `future.result()` raised %s" % error)
                print(error.traceback)  # traceback of the function
                result = ResultBase(sol=[], t_solve=self.timeout, timeout=self.timeout, type_result="OTHER")
                result.update_from_parameter_set(pset)

            # store in a pickle or something
            self.store_experiment(result)
                
        return task_done

    def run_single(self, pset):
        result_ds = np.zeros((pset.N+1, 2*pset.NB), dtype=np.double, order='F')
        D = pset.D
        D2 = pset.D2
        k = pset.k
        x0 = pset.x0
        xf = pset.xf
        N = pset.N
        NB = pset.NB
        fp_urdf = pset.fp_urdf
        j_type = pset.j_type

        # instantiate python wrapper of the ps-aghf implemented in c++
        aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)
        if self.set_obstacles:
            aghf_wrapper.set_obstacles(pset.obstacles, pset.obs_tau)

        # create rhs of the ode
        rhs_lam = lambda s_value, aps, dxds: \
            right_hand_side_scikits(s_value, aps, dxds, D, D2, k, x0, xf, N, NB, 
                                    result_ds, aghf_wrapper, **self.rhs_extra_args)
        
        # run the integration
        try:
            t_ini = time.time()
            # ipdb.set_trace()
            output = odeint(rhsfun=rhs_lam, tout=pset.s_span, y0=pset.aps, method=pset.method_name, 
                        max_steps=pset.max_steps, atol=pset.abs_tol, rtol=pset.rel_tol, old_api=False)
            t_solve = time.time() - t_ini
            sol = output.values.y
            type_result = "SUCCESS"
        except Exception as err:
            # Improve code to catch CVODE errors here and try to obtain the results up to that point
            print("exception: ", err)
            sol = []
            t_solve = self.timeout
            type_result = "CVODE_ERROR"
        
        # instantiate a result class
        result = ResultBase(sol=sol, t_solve=t_solve, timeout=self.timeout, type_result=type_result)
        result.update_from_parameter_set(pset)
        return result

    def run_parallel(self, max_workers=1):
            with ProcessPool(max_workers=max_workers, max_tasks=1) as pool:
                for ii, pset in enumerate(self.parameter_sets):
                    future = pool.schedule(self.run_single, args=(pset,), timeout=self.timeout)
                    callback = self.create_callback_mp(pset)
                    future.add_done_callback(callback)

    def run_sequential(self, num_trials):
        # will run each parameter set `num_trials` times
        for ii, pset in enumerate(self.parameter_sets):
            all_res = []
            for idx_trial in range(num_trials):
                res = self.run_single(pset)
                all_res.append(res)
            
            ipdb.set_trace()
            self.store_experiment(all_res)

    def test_run(self):
        pass

