"""
we use crocoddyl and as robot the kinova arm to test the frame placement capabilities. We will do 2 experiments:
1. Frame placement of the end effector.
2. Obstacle avoidance with sphere obstacles(or the closest in croco).
"""

import example_robot_data
import numpy as np
import crocoddyl
from scipy.io import savemat
from scipy.io import loadmat
import os
import math
import time
import inspect
import timeit
import pickle
import ipdb
import pinocchio as pin


def run_frame_placement(R_ee, pos_ee, robot_name, weight_x, weight_u, weight_ee, weight_ee_end, dt, t_total, x0, init_xs=None, init_us=None):
    """
    R_ee: np.ndarray: desired rotation of the end effector
    pos_ee: np.ndarray: desired position of the end effector
    robot_name: str: 
    weight_ee: weight for end effector pose error in the running cost
    weight_ee_end: weight for the end effector pose error in the final node
    """
    
    robot_model = example_robot_data.load(robot_name).model
    state = crocoddyl.StateMultibody(robot_model)
    actuation = crocoddyl.ActuationModelFull(state)

    # Form the cost function
    nu = state.nv

    # residual for ee
    ee_frame_residual = crocoddyl.ResidualModelFramePlacement(
        state,
        robot_model.getFrameId("end_effector"),
        pin.SE3(R_ee, pos_ee),
        nu,
    )
    # other residuals
    x_residual = crocoddyl.ResidualModelState(state, nu)
    u_residual = crocoddyl.ResidualModelControl(state, nu)
    # xf_residual = crocoddyl.ResidualModelState(state, xf, nu)

    # Create cost( here without activation, ActivationModelQuadTpl is used by default )
    ee_cost = crocoddyl.CostModelResidual(state, ee_frame_residual)
    x_reg_cost = crocoddyl.CostModelResidual(state, x_residual)
    u_reg_cost = crocoddyl.CostModelResidual(state, u_residual)

    # create the cost function
    running_cost_model = crocoddyl.CostModelSum(state)
    terminal_cost_model = crocoddyl.CostModelSum(state)

    running_cost_model.addCost("ee_pose", ee_cost, weight_ee)
    running_cost_model.addCost("x_reg", x_reg_cost, weight_x)
    running_cost_model.addCost("u_reg", u_reg_cost, weight_u)

    terminal_cost_model.addCost("ee_pose", ee_cost, weight_ee_end)

    # create a running model
    running_model = crocoddyl.IntegratedActionModelEuler(
        crocoddyl.DifferentialActionModelFreeFwdDynamics(
            state, actuation, running_cost_model
        ),
        dt,
    )

    # create a terminal model
    terminal_model = crocoddyl.IntegratedActionModelEuler(
        crocoddyl.DifferentialActionModelFreeFwdDynamics(
            state, actuation, terminal_cost_model
        ),
        0.0,
    )

    # get number of nodes from dt and t_total
    N = math.ceil(t_total / dt)

    # Generate the OCP
    problem = crocoddyl.ShootingProblem(x0, [running_model] * N, terminal_model)
    solver = crocoddyl.SolverFDDP(problem)
    # Set callbacks
    solver.setCallbacks(
        [
            # crocoddyl.CallbackVerbose(),
            crocoddyl.CallbackLogger(),
        ]
    )    
    
    if (init_xs is not None) and (init_us is not None):
        t_ini = time.time()
        solver.solve(init_xs, init_us)
        t_solve = time.time() - t_ini
    else:
        t_ini = time.time()
        solver.solve()
        t_solve = time.time() - t_ini        

    log = solver.getCallbacks()[0]
    U = np.array(log.us)
    X = np.array(log.xs)

    ipdb.set_trace()
    return X, U, t_solve


R_ee = np.eye(3)
pos_ee = np.array([-0.2197, 0.6493, 0.2849])
robot_name = "kinova_gen3"
weight_x = 1e-1
weight_u = 1e-1
weight_ee = 1
weight_ee_end = 1e3
dt = 1e-2
t_total = 2
q0 = np.pi/4 * np.ones(7)
qd_0 = np.zeros(7)
x0 = np.concatenate((q0, qd_0))

X, U, t_solve = run_frame_placement(R_ee, pos_ee, robot_name, weight_x, weight_u, weight_ee, weight_ee_end, dt, t_total, x0)

ipdb.set_trace()