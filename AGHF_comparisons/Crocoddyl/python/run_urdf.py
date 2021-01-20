# Note: This only works because I have modified the package example_robot_data
# to have the urdfs that I require. I did the modifications in the anaconda folder.

import example_robot_data
import numpy as np
import crocoddyl
from scipy.io import savemat
import os
import math
import time
import inspect
import timeit


def run_croco(x0, xf, weight_x=1e-2, weight_u=1e-3, weight_xf=1e3,
                       robot_name="custom_double_pendulum", dt=1e-2,
                       N=100):
    # If the following line fails, read the Note at the beginning of the 
    # script
    """
    NB: number of bodies

    Input:
    ------ 
    x0: np.array(2*NB): [q; qd] : initial condition
    xf: np.array(2*NB): [q; qd] : final condition
    weight_x: float: weight on the running cost function of the state x ||x||^2
    weight_u: float: weight on the running cost function of the control u ||u||^2
    weight_xf: float: weight on the final state
    robot_name: str: specifies the name of the robot for `example_robot_data`
    dt: float: discretization of time
    N: int: number of nodes 

    Output:
    -------
    X
    U
    """

    robot_model = example_robot_data.load(robot_name).model
    state = crocoddyl.StateMultibody(robot_model)
    actuation = crocoddyl.ActuationModelFull(state)

    # Formulate the cost function
    nu = state.nv
    runningCostModel = crocoddyl.CostModelSum(state)
    terminalCostModel = crocoddyl.CostModelSum(state)
    # residual terms
    xResidual = crocoddyl.ResidualModelState(state, nu)
    uResidual = crocoddyl.ResidualModelControl(state, nu)
    xfResidual = crocoddyl.ResidualModelState(state, xf, nu)
    # costs
    xRegCost = crocoddyl.CostModelResidual(state, xResidual)
    uRegCost = crocoddyl.CostModelResidual(state, uResidual)
    xfRegCost = crocoddyl.CostModelResidual(state, xfResidual)
    # add costs to cost model
    runningCostModel.addCost("uReg", uRegCost, weight_u)
    terminalCostModel.addCost("xfReg", xfRegCost, weight_xf)
    runningCostModel.addCost("xReg", xRegCost, weight_x) # So that the states are not huge

    # Next, we need to create an action model for running and terminal knots. The
    # forward dynamics (computed using ABA) are implemented
    # inside DifferentialActionModelFreeFwdDynamics.    
    runningModel = crocoddyl.IntegratedActionModelEuler(
        crocoddyl.DifferentialActionModelFreeFwdDynamics(
            state, actuation, runningCostModel
        ),
        dt,
    )
    terminalModel = crocoddyl.IntegratedActionModelEuler(
        crocoddyl.DifferentialActionModelFreeFwdDynamics(
            state, actuation, terminalCostModel
        ),
        0.0,
    )

    # Generate the OCP
    problem = crocoddyl.ShootingProblem(x0, [runningModel] * N, terminalModel)
    solver = crocoddyl.SolverFDDP(problem)
    # Set callbacks
    solver.setCallbacks(
        [
            # crocoddyl.CallbackVerbose(),
            crocoddyl.CallbackLogger(),
        ]
    )
    # Solve
    t_ini = time.time()
    solver.solve()
    t_solve = time.time() - t_ini

    # Get solutions
    log = solver.getCallbacks()[0]
    U = np.array(log.us)
    X = np.array(log.xs)
    return X, U, t_solve

def store_result(dict_parameters, fp):
    savemat(fp, dict_parameters)

def make_dict_storage(x0, xf, weight_x, weight_u, weight_xf, robot_name, dt,
                       N, X, U, t_solve, cost_helper):
    dict_parameters = {
        'x0': x0,
        'xf': xf,
        'weight_x': weight_x,
        'weight_u': weight_u,
        'weight_xf': weight_xf,
        'robot_name': robot_name,
        'dt': dt,
        'N': N,
        'X': X,
        'U': U,
        't_solve': t_solve,
        'cost_helper': cost_helper,
    }
    return dict_parameters

def test_run_double_pendulum():
    fp = "storage/test_double_pendulum.mat"
    x0 = np.array([np.pi/2, 0.0, 0.0, 0.0])
    xf = np.array([-np.pi/2, 0.0, 0.0, 0.0])
    weight_x = 1e-2
    weight_u = 1e-3
    weight_xf = 1e3
    robot_name = "custom_double_pendulum"
    t_final = 1
    dt = 1e-4
    # N = t_final
    N = math.ceil(t_final / dt)
    X, U, t_solve = run_croco(x0, xf, weight_x=weight_x, weight_u=weight_u, 
                              weight_xf=weight_xf, robot_name=robot_name,
                              dt=dt, N=N)
    print("t_solve: ", t_solve)
    cost_helper = inspect.getsource(run_croco)
    dict_parameters = make_dict_storage(x0, xf, weight_x, weight_u, 
                                         weight_xf, robot_name, dt,
                                         N, X, U, t_solve, cost_helper)
    store_result(dict_parameters, fp)

def test_run_kinova():
    fp = "storage/test_kinova.mat"
    x0 = np.array([-1.0, -1.0, -1.0, -1.0,-1.0, -1.0, -1.0,  -2.48810803,   0.17484752,   5.44867024, -10.67093101,
            3.74048155,  -1.46462768,   2.42287559])
    xf = np.array([-4.66060394, -2.40998571,  6.21577519,  1.68012623,  5.866344  ,
        -2.22999715, -0.14888382, -3.10241871, -0.8535074 , -6.6003043 , -1.06186214,  3.59863419,
        -3.54590153,  3.28717275])    
    weight_x = 1e-2
    weight_u = 1e-3
    weight_xf = 1e3
    robot_name = "kinova_gen3"
    t_final = 2
    dt = 1e-4
    # N = t_final
    N = math.ceil(t_final / dt)
    X, U, t_solve = run_croco(x0, xf, weight_x=weight_x, weight_u=weight_u, 
                              weight_xf=weight_xf, robot_name=robot_name,
                              dt=dt, N=N)
    print("t_solve: ", t_solve)
    cost_helper = inspect.getsource(run_croco)
    dict_parameters = make_dict_storage(x0, xf, weight_x, weight_u, 
                                         weight_xf, robot_name, dt,
                                         N, X, U, t_solve, cost_helper)
    store_result(dict_parameters, fp) 

if __name__ == "__main__":
    test_run_double_pendulum()
    test_run_kinova()
# execution_time = timeit.timeit("test_run_kinova()", setup="from __main__ import test_run_kinova", number=1)
# print(f"Execution Time: {execution_time} seconds")    