
# import sys
# sys.path.append("/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl")
# # There is probably a better way to do this.

# from croco_wrapper.fwd_sim import 

import example_robot_data
# NOTE: remember to manually modify example robot data  to use our kinova arm.

import numpy as np

from scipy.io import savemat
from scipy.io import loadmat
import os
import math
import time
import inspect
import timeit
import pickle
import ipdb
import time

import pinocchio as pin
import crocoddyl
import aligator
from aligator import manifolds
from proxsuite_nlp import constraints


# This might be the wrong way to do this
# TODO: handle imports better
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
sys.path.append("/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.cheb import Cheb

from aligator_wrapper.constants import ROT_NULL

def gen_init_guess(X0, Xf, ic_type, num_times, N, p):
    """
    NOTE: This function is repeated in Crocoddyl, work to improve this later.
    Generate initial guess.
    NOTE: we assume that the initial guess for us is 0 for all time.
    Args:
    -----
    X0: np.array(2*N, 1): [q; qd] : initial condition
    Xf: np.array(2*N, 1): [q; qd] : final condition
    ic_type: str: type of initial condition
    num_times: int: number of nodes
    t_final: float: final time
    N: int: number of bodies
    """
    cheb_ins = Cheb(p=p, N=N, X0=X0, Xf=Xf)

    if ic_type == "line":
        init_ps_values = cheb_ins.generate_ps_traj_line()
    elif ic_type == "low_acc":
        init_ps_values = cheb_ins.generate_ps_traj_min_accel_v2()
    else:
        raise ValueError(f"ic_type: {ic_type} not recognized")
    
    # time from 0 to t_final, with num_times nodes
    t_x = np.linspace(-1, 1, num_times)

    result_traj, _, _ = cheb_ins.get_joints_trajectory(init_ps_values, t_x)
    inits_xs = [result_traj[i, :].reshape(-1, 1) for i in range(result_traj.shape[0])]
    inits_us = [np.zeros(shape=(N, 1)) for _ in range(num_times-1)]
    # ipdb.set_trace()
    return inits_xs, inits_us


def gen_init_guess_from_q_traj(q_traj, N, num_times, X0, Xf):
    """
    NOTE: This function is repeated in Crocoddyl, work to improve this later.
    Input:
    -----
    q_traj: (n_samples, N), N: number of bodies
    N: int: number of bodies
    p: degree of the polynomial
    t_total: float: total time
    """
    n_samples_traj = q_traj.shape[0]
    cheb = Cheb(p=n_samples_traj-1, N=N, X0=X0, Xf=Xf)
    query_times = np.linspace(-1, 1, num_times+1)
    ps_values = cheb.generate_ps_traj_from_q_traj(q_traj)
    result_traj, q_states, q_dot_states = cheb.get_joints_trajectory(ps_values, query_times)
    
    inits_xs = [result_traj[i, :].reshape(-1, 1) for i in range(result_traj.shape[0])]
    inits_us = [np.ones(shape=(N, 1)) for _ in range(num_times)]
    # ipdb.set_trace()

    return inits_xs, inits_us

class SphereObstacle(aligator.StageFunction):
    def __init__(self, nq, ndx, nu, center, radius, robot_model, frame_id, robot_data) -> None:
        super().__init__(ndx, nu, 1)
        self.ndx = ndx
        self.center = center.copy()
        self.radius = radius.copy()
        self.robot_model = robot_model
        self.nq = nq
        self.frame_id = frame_id
        self.robot_data = robot_data
        
    
    def evaluate(self, x, u, y, data): # distance function
        q = x[ : self.nq ]
        pin.forwardKinematics(self.robot_model, self.robot_data, q)
        M: pin.SE3 = pin.updateFramePlacement(self.robot_model, self.robot_data, self.frame_id)
        diff = M.translation[:3].reshape(-1) - self.center.reshape(-1)
        res = np.dot(diff, diff) - (self.radius**2)
        data.value[:] -res
    
    def computeJacobians(self, x, u, y, data):
        q = x[ : self.nq]
        J = pin.computeFrameJacobian(self.robot_model, self.robot_data, q, self.frame_id, pin.LOCAL_WORLD_ALIGNED)
        pin.forwardKinematics(self.robot_model, self.robot_data, q)
        M: pin.SE3 = pin.updateFramePlacement(self.robot_model, self.robot_data, self.frame_id)
        err = M.translation - self.center
        data.Jx[:7] = -2 * J[0:3, :].T @ err


# def create_halfspace_sphere(ndx, nu, radius, pos, frame_id, robot_model):
#     """
#     Constraint : -z <= -radius, 
#     where z = d(joint_frame, pos)
#     thus 0 <= d(joint_frame, pos) - radius^2
#     or radius - d(joint_frame, pos) <= 0
#     """
#     frame_fun = aligator.FrameTranslationResidual(ndx, nu, robot_model, pos, frame_id)
#     frame_fun_z = aligator.LinearFunctionComposition(-1.0*frame_fun, np.array([radius**2]))

#     return frame_fun_z


# def run_obstacle_avoidance(obstacles, frame_names, run_obstacle_weights, fin_obstacle_weights, robot_name, 
#                            weight_x, weight_u, weight_xf, dt, t_total, x0, xf,
#                            alpha_log, init_xs=None, init_us=None):
    
def prepare_run_v2(init_xs, init_us, u0, x0, xf, obstacles, frame_names, robot, dt, t_total, w_x, w_u, w_xf, tol=1e-3,
                   max_threads=1, mu_init=1e-2, max_iters=200):
    robot_model = robot.model
    robot_data = robot.data
    nq = robot_model.nq
    nv = robot_model.nv
    nu = robot_model.nq # fully actuated

    space = manifolds.MultibodyPhaseSpace(robot_model)
    ndx = space.ndx

    ode_dynamics = aligator.dynamics.MultibodyFreeFwdDynamics(space)
    n_steps = int(t_total / dt)

    dynamics_model = aligator.dynamics.IntegratorSemiImplEuler(ode_dynamics, dt)

    # stages
    stages = []

    for ii in range(n_steps):

        cost_stack = aligator.CostStack(space, nu)

        # reg cost
        x_reg_cost = aligator.QuadraticStateCost(space, nu, xf, w_x*np.eye(ndx)*dt)
        cost_stack.addCost(x_reg_cost)

        # u cost
        u_reg_cost = aligator.QuadraticControlCost(space, u0, w_u * np.eye(nu)*dt)
        cost_stack.addCost(u_reg_cost)

        stage = aligator.StageModel(cost_stack, dynamics_model)

        for idx_obstacle in range(obstacles.shape[1]):
            pos_obs = obstacles[0 : 3, idx_obstacle]
            radius_obs = obstacles[3, idx_obstacle]
            for frame_name in frame_names:
                frame_id = robot_model.getFrameId(frame_name)
                sphere = SphereObstacle(nq, ndx, nu, pos_obs, radius_obs, robot_model, frame_id, robot_data)

                stage.addConstraint(sphere, constraints.NegativeOrthant())

        stages.append(stage)

    # empty terminal cost
    # term_cost = aligator.CostStack(space, nu)
    term_cost = aligator.QuadraticStateCost(space, nu, xf, w_xf*np.eye(ndx))
 
    # problem
    problem = aligator.TrajOptProblem(x0, stages, term_cost)

    # NOTE: add terminal constraint
    # add terminal constraint
    terminal_constraint = aligator.StageConstraint(
        aligator.StateErrorResidual(space, nu, xf),
        constraints.EqualityConstraintSet(),
    )
    problem.addTerminalConstraint(terminal_constraint)   

    # solver
    # verbose = aligator.VerboseLevel.VERBOSE
    # solver = aligator.SolverProxDDP(tol, mu_init, verbose=verbose)
    solver = aligator.SolverProxDDP(tol, mu_init)
    solver.max_iters = max_iters
    solver.setup(problem)
    solver.setNumThreads = max_threads
    
    t_ini = time.time()
    solver.run(problem, init_xs, init_us)
    t_solve = time.time() - t_ini
    res = solver.results
    ipdb.set_trace()
    return res, t_solve
                



# def prepare_run(x0, xf, obstacles, frame_names, robot, dt, t_total, weight_x=None, weight_u=None, tol=1e-3,
#                 max_threads=1):
#     """
#     Inputs:
#     ------
#     obs_mat_values: (4, n_obstacles)
#     """

#     robot_model = robot.model
#     robot_data = robot.data

#     # Does everything except running the optimization.
#     # for obs in list_geom_obstacles:
#     #     robot.collision_model.addGeometryObject(obs)
    
#     # get number of nodes from dt and t_total
#     n_nodes = int( math.ceil(t_total / dt) )

#     # set up ode dynamics
#     space = manifolds.MultibodyPhaseSpace(robot_model)
#     ode_dynamics = aligator.dynamics.MultibodyFreeFwdDynamics(space)
#     dynamics_model = aligator.dynamics.IntegratorSemiImplEuler(ode_dynamics, dt)


#     nq = robot_model.nq
#     nv = robot_model.nv
#     nu = nq # fully actuated assumption
#     nx = space.ndx # dimension of the state space

#     # ipdb.set_trace()

#     # neutral_x = space.neutral() # neutral position
#     # neutral_x = np.zeros((nx))
#     neutral_x = space.neutral()
#     neutral_u = np.zeros((nu))    

#     # create sphere obstacles functions for all joints
#     sphere_obs_instances = []

#     for idx_obstacle in range(obstacles.shape[1]):
#         pos_obs = obstacles[0 : 3, idx_obstacle]
#         radius_obs = obstacles[3, idx_obstacle]
#         print("pos_obs.shape: ", pos_obs.shape)
#         print("radius_obs: ", radius_obs)
#         for frame_name in frame_names:
#             frame_id = robot_model.getFrameId(frame_name)
#             sphere_obs_instances.append( 
#                 SphereObstacle(nq, nx, nu, pos_obs, radius_obs, robot_model, frame_id, robot_data)
#             )

#     # Create the cost function
#     stages = []
    
#     for ii in range(n_nodes):

#         # create cost stack
#         cost_stack = aligator.CostStack(space, nu)

#         # # cost x
#         if weight_x is not None:
#             x_reg_cost = aligator.QuadraticStateCost(space, nu, neutral_x, weight_x * np.eye(nx) * dt ) # some examples multiply by dt others don't...
#             # x_reg_cost = aligator.QuadraticStateCost(space, nu, neutral_x, weight_x * np.eye(nx) ) # some examples multiply by dt others don't...
#             cost_stack.addCost(x_reg_cost)
            
#         # # cost u
#         if weight_u is not None:
#             u_reg_cost = aligator.QuadraticControlCost(space, np.zeros(nu), weight_u * np.eye(nu) * dt)
#             # u_reg_cost = aligator.QuadraticControlCost(space, np.zeros(nu), weight_u * np.eye(nu) )
#             cost_stack.addCost(u_reg_cost)

#         # create stage
#         stage = aligator.StageModel(cost_stack, dynamics_model)            

#         # NOTE: removing obstacles        
#         # Add sphere obstacles
#         for sphere_obs in sphere_obs_instances:
#             stage.addConstraint( sphere_obs, constraints.NegativeOrthant() )
    
#         stages.append( stage )

#     """
#     Multiple of their examples add a terminal cost on the state even though
#     they are already enforcing an EqualityConstraint on the final state.
#     Here I am not doing that.
#     """
#     # add terminal cost
#     term_cost = aligator.CostStack(space, nu) # empty terminal cost

#     # create traj opt problem
#     problem = aligator.TrajOptProblem( x0, stages, term_cost)

#     # NOTE: add terminal constraint
#     # add terminal constraint
#     terminal_constraint = aligator.StageConstraint(
#         aligator.StateErrorResidual(space, nu, xf),
#         constraints.EqualityConstraintSet(),
#     )
#     problem.addTerminalConstraint(terminal_constraint)

#     # create solver with default args
#     solver = aligator.SolverProxDDP(tol, verbose=aligator.VERBOSE)
#     callback = aligator.HistoryCallback()
#     solver.registerCallback("hist", callback)
#     solver.setNumThreads(max_threads)
#     solver.setup(problem)

#     # init_us = [np.zeros(nu) for _ in range(n_nodes)]
#     # init_xs = aligator.rollout(dynamics_model, x0, init_us).tolist()
#     # solver.run(problem, init_xs, init_us)
#     # res = solver.results    
#     ipdb.set_trace()
#     return solver, problem

def run_aligator(solver, problem, init_xs, init_us):
    solver.run(problem, init_xs, init_us)
    res = solver.results
    return res


