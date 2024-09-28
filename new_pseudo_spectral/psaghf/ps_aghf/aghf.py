from .cheb import Cheb
from .parameter_set import ParameterSetBase
from .parameter_set import ParameterSetActivatedState
from .parameter_set import ParameterSetActivatedSimpleSphere
from .utils import load_from_pickle
from pybinding_lib import aghf_pybind
from .result import ResultBase

import ipdb
import numpy as np
import pinocchio as pin
import scipy.integrate as integrate


class Aghf(Cheb):
    def __init__(self, pset, print_debug=False, log_fn="log.txt", abs_tol_lagr=1e-10, 
                 rel_tol_lagr=1e-10, mode="general", use_jacobian=True):
        """
        pset: instance of ParameterSetBase
        print_debug: bool : True means to print debugging information and compute the lagrangian
        log_fn: string: which log file to print the output of the print statement
        abs_tol_lagr: float: absolute tolerance in the integration of the lagrangian
        rel_tol_lagr: float: relative tolerance in the integration of the lagrangian
        k_cons : float : penalty parameter for the constraints
        """

        super().__init__(p=pset.p, N=pset.N, X0=pset.X0, Xf=pset.Xf)
        self.model = pin.buildModelFromUrdf(pset.fp_urdf)

        # dXi_ds only considers the nodes that we are evolving, thus, p-1 rows
        self.dXi_e_ds = np.zeros(shape=(self.p-1, 2*self.N), dtype=np.double, order='F')
        self.J_rhs = np.zeros(shape=( (self.p-1) * 2 * self.N, (self.p-1) * 2 * self.N ), order='F')

        self.print_debug = print_debug
        self.k = pset.k
        self.fp_urdf = pset.fp_urdf
        self.j_type = pset.j_type
        self.mode = mode

        if hasattr(pset, 'k_cons'):
            # This is the code that will be used with the new formulation of the barrier function
            # b_i(x) = k_cons * g_i(x)^2 * S( g_i( x ) )
            self.k_cons = pset.k_cons

        if mode == "general":
            if use_jacobian:
                # print("Using the Jacobian")
                # ipdb.set_trace()
                self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type, 
                                                                  self.D_ps, self.D2_ps)
            else:
                # print("NOT using the Jacobian")
                self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type)
        else:
            raise ValueError("mode has to be general.")

        self.log_fn = log_fn
        self.abs_tol_lagr = abs_tol_lagr
        self.rel_tol_lagr = rel_tol_lagr

        # NOTE: this logic has to be modified for the case where we have both state and sphere obstacle constraints.
        # set up state constraints
        if isinstance(pset, ParameterSetActivatedState):
            # print("Setting activated state constraints")
            self.aghf_wrapper.set_activated_state_limits(pset.x_lower, pset.x_upper, pset.c_cons, 
                                                         self.k_cons)
        elif isinstance(pset, ParameterSetActivatedSimpleSphere):
            # print("Setting activated obstacle constraints")
            self.aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons, pset.k_cons)

        # NOTE: the commented section corresponds to the old implementation that we will no longer use.
        # else:
        #     # This is the interface for our old implementation that uses L_cons = L * barrier(x)
        #     if mode == "general":
        #         self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type)
        #     elif mode == "doubleint":
        #         self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.k, self.N)
        #     elif mode == "spiral":
        #         self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.k, self.N)
        #     elif mode == "doubleint_vel_cons":
        #         self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.k, self.N)
        #     else:
        #         raise ValueError("mode has to be general, doubleint, spiral, or doubleint_vel_cons")

        #     self.log_fn = log_fn
        #     self.abs_tol_lagr = abs_tol_lagr
        #     self.rel_tol_lagr = rel_tol_lagr

        #     # Initialize obstacles if received a pset that is of type ParameterSetWorld
        #     if isinstance(pset, ParameterSetWorld):
        #         if pset.num_obstacles > 0:
        #             self.aghf_wrapper.set_obstacles(pset.obstacles, pset.obs_tau)
            
        #     if state_constraints is not None:
        #         tau_sc = state_constraints['tau']
        #         state_limit_lower = state_constraints['lower']
        #         state_limit_upper = state_constraints['upper']
        #         # ipdb.set_trace()
        #         self.aghf_wrapper.set_state_limits(state_limit_lower, state_limit_upper, tau_sc)

        
    def rhs_pde_scikits(self, s, ps_values, d_ps_values_ds_sk):
        # TODO: Remove this check from the release version, this is only here because for certain s_max cv_ode
        # fails to integrate and instead of raising an error it returns nans as ps_values. Thus, we stop it before 
        # sending that nan ps_values to c++ and producting a core dump.
        if np.isnan(ps_values[0]):
            # This will allow us to get the results so far.
            return -1

        d_ps_values_ds = self.rhs_pde(s, ps_values)
        d_ps_values_ds_sk[:] = d_ps_values_ds.flatten()
        return 0

    def rhs_pde(self, s, ps_values):
        """
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
        Retuns:
            d_ps_values_ds: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        """
        Xi_e, dXi_e, ddXi_e = self.get_Xi_dXi_ddXi_evol(ps_values)

        # This is the code that will be used with the new formulation of the barrier function
        self.aghf_wrapper.update_NMT_aug(Xi_e, dXi_e, ddXi_e, self.p - 1 , self.dXi_e_ds)

        # NOTE: We are not supporting our old implementation anymore.
        # else:
        #     if self.mode == "general":
        #         # ipdb.set_trace()
        #         self.aghf_wrapper.update_NMT(Xi, dXi, ddXi, self.p + 1, self.dXi_ds)
        #     elif self.mode == "spiral":
        #         self.aghf_wrapper.update_NMT_spiral(Xi, dXi, ddXi, self.p + 1, self.dXi_ds)
        #     elif self.mode == "doubleint":
        #         self.aghf_wrapper.update_NMT_doubleint(Xi, dXi, ddXi, self.p + 1, self.dXi_ds)
        #     elif self.mode == "doubleint_vel_cons":
        #         self.aghf_wrapper.update_NMT_doubleint_vel_cons(Xi, dXi, ddXi, self.p + 1, self.dXi_ds)

        d_ps_values_ds = self.decode_evol(self.dXi_e_ds)

        if self.print_debug:
            # means we compute the lagrangian and print stuff for all attempted steps
            Xi = self.encode(ps_values)
            dXi = np.dot(self.D, Xi)
            action_functional = self.get_action_functional(Xi, dXi)
            log_string = "s_value value: %f norm(dxds): %f Actional: %f" % (s, np.linalg.norm(d_ps_values_ds), action_functional)
            print(log_string)
            with open(self.log_fn, 'a') as log_file:
                print(log_string, file=log_file)

        return d_ps_values_ds
    
    def compute_jacobian(self, s, ps_values, h=1e-8):
        """
        Computes the Jacobian of the rhs_pde function using central difference scheme.
        NOTE: THIS IS ONLY USED FOR DEBUGGING PURPOSES!
        
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
            h: float: perturbation size for finite difference
        
        Returns:
            jacobian: np.ndarray: Jacobian matrix of shape ((p-1) * 2*N, (p-1) * 2*N)
        """
        # ipdb.set_trace()
        n = ps_values.shape[0]
        jacobian = np.zeros((n, n))

        for i in range(n):
            ps_values_pos = np.copy(ps_values)
            ps_values_neg = np.copy(ps_values)
            
            ps_values_pos[i] += h
            ps_values_neg[i] -= h
            f_pos = self.rhs_pde(s, ps_values_pos).reshape(-1)
            f_neg = self.rhs_pde(s, ps_values_neg).reshape(-1)
            
            jacobian[:, i] = (f_pos - f_neg) / (2 * h)
        
        return jacobian
        
    def jac_rhs_pde_scikits(self, s, ps_values, d_ps_values_ds, J):
        """
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
            d_ps_values_ds: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        Modified in-place:
            J: np.ndarray: (2 * N * (p-1), 2 * N * (p-1)): jacobian matrix that will be modified in place
        """

        Xi_e, dXi_e, ddXi_e = self.get_Xi_dXi_ddXi_evol(ps_values)
        # print(np.sum(np.isnan(Xi_e)))
        # print(np.sum(np.isnan(dXi_e)))
        # print(np.sum(np.isnan(ddXi_e)))
        # print(self.p-1)
        # print("b")
        self.aghf_wrapper.get_NMT_jac(Xi_e, dXi_e, ddXi_e, self.p - 1, self.J_rhs)
        # Jnum = self.compute_jacobian(s, ps_values, h=1e-8)
        # Jac_err = self.J_rhs - Jnum 
        # np.set_printoptions(threshold=np.inf)
        # np.set_printoptions(linewidth=400)
        # print("###################### JAC ERR #######################")
        # print(Jac_err)
        # ipdb.set_trace()
        
        # self.J_rhs = self.compute_jacobian(s, ps_values, h=1e-8)
        J[:, :] = self.J_rhs[:, :]
        # print("a")

        return 0


    def rhs_pde_scikits_doubleint(self, s, ps_values, d_ps_values_ds_sk):
        d_ps_values_ds = self.rhs_pde_doubleint(s, ps_values)
        for ii in range( (self.p - 1) * 2 * self.N):
            d_ps_values_ds_sk[ii] = d_ps_values_ds[ii][0]
        return 0

    def rhs_pde_doubleint(self, s, ps_values):
        """
        Args:
            s: float: value of how far along we are in the deformation
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
        Retuns:
            d_ps_values_ds: np.ndarray: (2*N*(p-1)) : flattened dXi/ds not considering the boundary conditions
        """
        Xi = self.encode(ps_values)
        dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
        ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')
        
        self.aghf_wrapper.update_NMT_doubleint(Xi, dXi, ddXi, self.p + 1, self.dXi_ds)
        d_ps_values_ds = self.decode(self.dXi_ds)

        if self.print_debug:
            # means we compute the lagrangian and print stuff for all attempted steps
            action_functional = self.get_action_functional(Xi, dXi)
            log_string = "s_value value: %f norm(dxds): %f Actional: %f" % (s, np.linalg.norm(d_ps_values_ds), action_functional)
            print(log_string)
            with open(self.log_fn, 'a') as log_file:
                print(log_string, file=log_file)
        return d_ps_values_ds

    def get_action_functional(self, Xi, dXi):
        integrand_lam = lambda t: self.integrand_action_functional(t, Xi, dXi)
        # When integrating for the lagrangian we ignore the boundaries.
        action_functional = integrate.quad(integrand_lam, self.cheb_t[-2], self.cheb_t[1],
                                           epsabs=self.abs_tol_lagr, 
                                           epsrel=self.rel_tol_lagr)[0]
        return action_functional

    
    def integrand_action_functional(self, t, Xi, dXi):
        # NOTE: In the future this will be computed in c++.
        """
        Computes the lagrangian for any t
        Args:
            t: 
            Xi: np.ndarray: ( (p+1) , 2 * N): 
            dXi: np.ndarray: ( (p+1) , 2 * N): time derivative of Xi
        """
        base_time = self.get_q_mat(np.array([t])).squeeze()

        X = np.zeros(shape=(1, 2 * self.N))
        dX = np.zeros(shape=(1, 2 * self.N))

        for ii in range(2 * self.N):
            X[0, ii] = base_time @ self.get_cheb_coeffs(Xi[:, ii])
            dX[0, ii] = base_time @ self.get_cheb_coeffs(dXi[:, ii])
        L_store = np.zeros(1)
        self.update_L(X, dX, L_store)
        return L_store[0]

    def update_L(self, X, dX, L_store):
        # NOTE: In the future this will be computed in c++.
        # NOTE: This does not take into account any kind of barrier function.
        """
        Updates L_store with the value of the lagrangian.
        Args:
            X: (num_samples, 2*N) : each row corresponds to a state
            dX: (num_samples, 2*N) : each row corresponds to a time derivative state
        Modified in-place:
            L_store: (num_samples,): each value corresponds to the lagrangian for that sample
        """
        tau = np.zeros(self.N)
        dX_minus_Fd = np.zeros(2 * self.N)
        K_diag = np.eye(self.N) * self.k
        G = np.eye(2 * self.N)
        D = np.eye(self.N)
        data = self.model.createData()
        G[ : self.N, : self.N ] = K_diag
        num_samples = X.shape[0]

        for ii in range(num_samples):
            # Extract
            X_p1 = X[ ii, : self.N ]
            X_p2 = X[ ii, self.N : ]
            dX_p1 = dX[ ii, : self.N ]
            dX_p2 = dX[ ii, self.N : ]
            # Compute acceleration
            ddQ = pin.aba(self.model, data, X_p1, X_p2, tau)
            # Compute parts of the lagrangian
            dX_minus_Fd[ : self.N ] = dX_p1 - X_p2
            dX_minus_Fd[ self.N : ] = dX_p2 - ddQ
            # Compute the mass matrix and update G
            pin.crba(self.model, data, X_p1)
            D[:, :] = data.M
            G[self.N : self.N + self.N, self.N : self.N + self.N] = np.dot(D, D)
            L_store[ii] = dX_minus_Fd.T @ G @ dX_minus_Fd

class PostAghf(Aghf):
    def __init__(self, fp_result, fp_urdf=None):
        # Have not considered the case where the stored pickle is a list of dictionaries
        # versus when each pickle is a dictionary.

        # `temp_result` can be a List[Result] or Result
        # List[Result] means that we used Experiment.run_sequential with num_trials > 1
        # Result means that we used Experiment.run_sequential with num_trials = 1 OR Experiment.run_parallel

        # this is my hacky way to do a constructor overload
        if isinstance(fp_result, str):
            temp_result = load_from_pickle(fp_result)
        elif isinstance(fp_result, ResultBase):
            temp_result = fp_result
        else:
            raise ValueError("fp_result has to be a string or a ResultBase instance")
        
        self.s_span = None
        # This is a temporary thing
        self.first_result = None

        if isinstance(temp_result, list):
            self.pset = ParameterSetBase.create_instance_from_result(temp_result[0])
            self.first_result = temp_result[0]
            self.s_span = temp_result[0].s_span
            if hasattr(temp_result[0], "k_cons"):
                self.pset.c_cons = temp_result[0].c_cons
                self.pset.k_cons = temp_result[0].k_cons            
        else:
            self.pset = ParameterSetBase.create_instance_from_result(temp_result)
            self.first_result = temp_result
            self.s_span = temp_result.s_span
            if hasattr(temp_result, "k_cons"):
                self.pset.c_cons = temp_result.c_cons
                self.pset.k_cons = temp_result.k_cons               
    
        
        if fp_urdf:
            self.pset.fp_urdf = fp_urdf

        # ipdb.set_trace()
        super().__init__(self.pset)
    
    def compute_d_ps_values_ds(self, Xi_e, dXi_e, ddXi_e):
        self.aghf_wrapper.update_NMT_aug(Xi_e, dXi_e, ddXi_e, self.p - 1 , self.dXi_e_ds)
        d_ps_values_ds = self.decode_evol(self.dXi_e_ds)
        return d_ps_values_ds
    
    def compute_joint_vel_dif(self, Xi_e, dXi_e):
        #compute_xp2_dxp1_dif
        # dif = Xi[:, self.N : ] - dXi[:,  : self.N ]
        # return np.linalg.norm(dif)

        # abs_dif = np.abs(Xi[:, self.N : ] - dXi[:,  : self.N ])        
        # n_elems = abs_dif.size
        # res = np.sum(abs_dif) / n_elems
        # return res
        
        abs_dif = np.abs(Xi_e[:, self.N : ] - dXi_e[:,  : self.N ])
        avg_abs_dif = np.sum(abs_dif, axis=0) / (self.p + 1)
        res = np.max(avg_abs_dif)
        # ipdb.set_trace()

        return res
        
    def compute_joint_accel_dif(self, dXi_e, ddXi_e):
        """
        Args:
            dXi_e: np.ndarray: ( (p-1) , 2 * N)
            ddXi_e: np.ndarray: ( (p-1) , 2 * N)
        """
        # dif = dXi[:, self.N : ] - ddXi[:, : self.N ]
        # return np.linalg.norm(dif)
        # abs_dif = np.abs(dXi[:, self.N : ] - ddXi[:, : self.N ])
        # n_elems = abs_dif.size
        # return np.sum(abs_dif) / n_elems
        

        abs_dif = np.abs(dXi_e[:, self.N : ] - ddXi_e[:,  : self.N ])
        avg_abs_dif = np.sum(abs_dif, axis=0) / (self.p + 1)
        res = np.max(avg_abs_dif)        
        return res    
    
    def compute_qdd(self, ps_values, dt):
        num_points = int((2 / dt) + 1) 
        t = np.linspace(-1, 1, num_points)        

        # q, qd, qdd = self.get_q_qd_qdd(ps_values, t)

        X_spec_t, Xd_spec_t = self.get_X_Xd_spec_t(ps_values, t)
        q = X_spec_t[:, : self.N]
        qd = X_spec_t[:, self.N : ]
        qdd = Xd_spec_t[:, self.N : ]
        return q, qd, qdd, t
    
    @staticmethod
    def compute_u_matrix_static(q, qd, qdd, model, num_threads=1):
        """
        Args:
            q: np.ndarray: (len(t), N)
            qd: np.ndarray: (len(t), N)
            qdd: np.ndarray: (len(t), N)
            model: pin.Model: model of the robot
            dt: float: time step to discretize time
            t: time at which we want values of the trajectory, 
                has to be [-1, 1] : np.ndarray (l,)
            num_threads: int: number of threads to use in the computation
        Returns:
            tau: np.ndarray: (len(t), N)
        """
        # Pinocchio expects matrices to be (N, batch_size)
        q = q.T
        qd = qd.T
        qdd = qdd.T
        pool = pin.ModelPool(model)
        # num_threads = pin.omp_get_max_threads()
        num_threads = 1
        tau = pin.rnea(num_threads, pool, q, qd, qdd)
        tau = tau.T
        return tau
    
    def compute_u_matrix(self, q, qd, qdd, num_threads=1):
        """
        Args:
            q: np.ndarray: (len(t), N)
            qd: np.ndarray: (len(t), N)
            qdd: np.ndarray: (len(t), N)
            dt: float: time step to discretize time
            t: time at which we want values of the trajectory, has to be [-1, 1] : np.ndarray (l,)
            num_threads: int: number of threads to use in the computation
        Returns:
            tau: np.ndarray: (len(t), N)
        """
        # Pinocchio expects matrices to be (N, batch_size)
        q = q.T
        qd = qd.T
        qdd = qdd.T
        pool = pin.ModelPool(self.model)
        # num_threads = pin.omp_get_max_threads()
        num_threads = 1
        tau = pin.rnea(num_threads, pool, q, qd, qdd)
        tau = tau.T
        return tau

    def compute_u_sq(self, q, qd, qdd, dt):
        """
        Args:
            q: np.ndarray: (len(t), N)
            qd: np.ndarray: (len(t), N)
            qdd: np.ndarray: (len(t), N)
            dt: float: time step to use for the riemman sum
        Returns:
            u_sq: float: value of the riemman sum of the norm of the torques squared
        """

        # q_states, qd_states, qdd_states = self.get_q_qd_qdd()
        # num_points = int((2 / dt) + 1)
        # t = np.linspace(-1, 1, num_points)

        # q, qd, qdd = self.get_q_qd_qdd(ps_values, t)

        # X_spec_t, Xd_spec_t = self.get_X_Xd_spec_t(ps_values, t)
        # q = X_spec_t[:, : self.N]
        # qd = X_spec_t[:, self.N : ]
        # qdd = Xd_spec_t[:, self.N : ]
        # q, qd, qdd = self.get_q_qd_qdd(ps_values, t)

        # Pinocchio expects matrices to be (N, batch_size)
        # q = q.T
        # qd = qd.T
        # qdd = qdd.T
        # pool = pin.ModelPool(self.model)
        # # num_threads = pin.omp_get_max_threads()
        # num_threads = 1
        # tau = pin.rnea(num_threads, pool, q, qd, qdd)
        # tau = tau.T

        tau = self.compute_u_matrix(q, qd, qdd)

        # compute u_sq
        # ipdb.set_trace()
        if len(tau.shape) == 1:
            u_sq = np.sum(tau * tau, axis=0) * dt
        else:
            # ipdb.set_trace()
            norm_u_real = np.sum(tau * tau, axis=1)
            # riemman sum to integrate
            u_sq = dt * np.sum(norm_u_real)
            # ipdb.set_trace()
        return u_sq, tau

    def compute_u_sq_doubleint(self, ps_values, dt):
        """
        Args:
            ps_values: np.ndarray: ( (p-1) * 2*N , 1 )
            dt: float: time step to use for the riemman sum
        Returns:
            u_sq: float: value of the riemman sum of the norm of the torques squared
        """
        num_points = int((2 / dt) + 1) 
        t = np.linspace(-1, 1, num_points)        

        # q_states, qd_states, qdd_states = self.get_q_qd_qdd()
        _, Xd_spec_t = self.get_X_Xd_spec_t(ps_values, t)
        qdd = Xd_spec_t[:, self.N : ]

        # compute u_sq
        norm_u_real = np.sum(qdd * qdd, axis=1)
        # riemman sum to integrate
        u_sq = dt * np.sum(norm_u_real)
        return u_sq

    def compute_u_sq_spiral(self, ps_values, dt, A, B):
        """
        This function assumes that B = [0; b]
        """
        num_points = int((2 / dt) + 1) 
        t = np.linspace(-1, 1, num_points)        

        # q_states, qd_states, qdd_states = self.get_q_qd_qdd()
        X_spec_t, Xd_spec_t = self.get_X_Xd_spec_t(ps_values, t)
        q = X_spec_t[:, : self.N]
        qd = X_spec_t[:, self.N : ]
        qdd = Xd_spec_t[:, self.N : ]

        # extract control
        # ipdb.set_trace()
        res = A[1, :].reshape(1, -1) @ X_spec_t.T
        u = ( qdd - res.T ) / B[1][0]
        u = u.reshape(-1)
        # u = ( qdd - A[1, :] @ X_spec_t ) / B[1][0]
        u_sq = np.sum(u * u, axis=0) * dt
        return u_sq

    def compute_along_s(self, dt, sol):
        """
        Args:
            dt: float: time step to use for the riemman sum
        """
        # computes cout / actoin_function / vel_dif along s_span
        # ipdb.set_trace()
        num_trajectories = sol.shape[0]
        s_span = self.s_span
        real_s_span = s_span[ : num_trajectories]

        # action_functional_vec = np.zeros_like(s_span)
        # vel_dif_vec = np.zeros_like(s_span)
        # accel_dif_vec = np.zeros_like(s_span)
        # norm_ps_values_ds_vec = np.zeros_like(s_span)
        # u_sq_vec = np.zeros_like(s_span)
        action_functional_vec = np.zeros(num_trajectories)
        vel_dif_vec = np.zeros(num_trajectories)
        accel_dif_vec = np.zeros(num_trajectories)
        norm_dps_values_ds_vec = np.zeros(num_trajectories)
        u_sq_vec = np.zeros(num_trajectories)
        

        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        Q_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
        Qd_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
        Qdd_mat = np.zeros(shape=(num_trajectories, num_points, self.N), dtype=np.double)
        U_mat = np.zeros(shape=(num_trajectories, num_points, self.N))

        for ii in range(num_trajectories):
            # print(f"{ii} /  {len(real_s_span)}")
            ps_values = sol[ii, :]
            Xi = self.encode(ps_values)
            dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
            ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')
            Xi_e, dXi_e, ddXi_e = self.get_Xi_dXi_ddXi_evol(ps_values)

            # ------------------------------------------------------------ #
            # NOTE: # NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:
            # I commented this line because we didn't need this value
            # for post processing and it was taking too much computation
            # time
            
            action_functional_vec[ii] = self.get_action_functional(Xi, dXi)

            # NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:# NOTE:
            # ------------------------------------------------------------ #

            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
            d_ps_values_ds = self.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_e)

            # n_elems = d_ps_values_ds.size
            # norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds) / n_elems
            norm_dps_values_ds_vec[ii] = np.linalg.norm(d_ps_values_ds, ord=np.inf)

            q, qd, qdd = self.get_q_qd_qdd(ps_values, t)
            Q_mat[ii, :, :] = q
            Qd_mat[ii, :, :] = qd
            Qdd_mat[ii, :, :] = qdd
            u_sq_U_mat = self.compute_u_sq(q, qd, qdd, dt)
            u_sq_vec[ii] = u_sq_U_mat[0]
            # ipdb.set_trace()
            U_mat[ii, :, :] = u_sq_U_mat[1].reshape(-1, self.N)

        return action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
               u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat

    # NOTE: not supported
    # def compute_along_s_doubleint(self, dt, sol):
    #     s_span = self.s_span
    #     vel_dif_vec = np.zeros_like(s_span)
    #     accel_dif_vec = np.zeros_like(s_span)
    #     norm_ps_values_ds_vec = np.zeros_like(s_span)
    #     u_sq_vec = np.zeros_like(s_span)

    #     for ii, s in enumerate(s_span):
    #         # print(f"{ii} /  {len(s_span)}")
    #         ps_values = sol[ii, :]
    #         Xi = self.encode(ps_values)
    #         dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
    #         ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')         
    #         vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi, dXi)
    #         accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi, ddXi)
    #         norm_ps_values_ds_vec[ii] = np.linalg.norm(self.compute_d_ps_values_ds(Xi, dXi, ddXi))
    #         u_sq_vec[ii] = self.compute_u_sq_doubleint(ps_values, dt)

    #     return vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec
    
    def compute_along_s_spiral(self, dt, sol, A, B):
        s_span = self.s_span

        num_trajectories = sol.shape[0]
        s_span = self.s_span
        real_s_span = s_span[ : num_trajectories]

        vel_dif_vec = np.zeros_like(s_span)
        accel_dif_vec = np.zeros_like(s_span)
        norm_ps_values_ds_vec = np.zeros_like(s_span)
        u_sq_vec = np.zeros_like(s_span)

        for ii, s in enumerate(s_span):
            # print(f"{ii} /  {len(s_span)}")
            ps_values = sol[ii, :]
            Xi = self.encode(ps_values)
            dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
            ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')         
            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi, dXi)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi, ddXi)
            norm_ps_values_ds_vec[ii] = np.linalg.norm(self.compute_d_ps_values_ds(Xi, dXi, ddXi))
            u_sq_vec[ii] = self.compute_u_sq_spiral(ps_values, dt, A, B)

        return vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec, real_s_span    

    def compute_ini_fin_quantities(self, dt, sol):
        # TODO: Merge this function with compute_along_s
        num_points = int((2 / dt) + 1)
        t = np.linspace(-1, 1, num_points)

        action_functional_vec = np.zeros(shape=(2))
        vel_dif_vec = np.zeros(shape=(2))
        accel_dif_vec = np.zeros(shape=(2))
        norm_ps_values_ds_vec = np.zeros(shape=(2))
        u_sq_vec = np.zeros(shape=(2))

        Q_mat = np.zeros(shape=(2, num_points, self.N))
        Qd_mat = np.zeros(shape=(2, num_points, self.N))
        Qdd_mat = np.zeros(shape=(2, num_points, self.N))
        

        for ii in range(2):
            idx = 0 if ii == 0 else -1

            ps_values = sol[idx, :].reshape(-1, 1)
            Xi = self.encode(ps_values)
            dXi = np.dot(self.D, Xi).astype(dtype=np.double, order='F')
            ddXi = np.dot(self.D2, Xi).astype(dtype=np.double, order='F')            
            Xi_e, dXi_e, ddXi_e = self.get_Xi_dXi_ddXi_evol(ps_values)

            action_functional_vec[ii] = self.get_action_functional(Xi, dXi)
            vel_dif_vec[ii] = self.compute_joint_vel_dif(Xi_e, dXi_e)
            accel_dif_vec[ii] = self.compute_joint_accel_dif(dXi_e, ddXi_e)
            norm_ps_values_ds_vec[ii] = np.linalg.norm(self.compute_d_ps_values_ds(Xi_e, dXi_e, ddXi_e))

            q, qd, qdd = self.get_q_qd_qdd(ps_values, t)
            Q_mat[ii, :, :] = q
            Qd_mat[ii, :, :] = qd
            Qdd_mat[ii, :, :] = qdd
            u_sq_vec[ii], _= self.compute_u_sq(q, qd, qdd, dt)

        return action_functional_vec, vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec, Q_mat, Qd_mat, Qdd_mat, t

    def get_q_traj_ini_fin(self, sol):
        q_traj_ini = np.zeros(shape=(self.p + 1, self.N))
        q_traj_end = np.zeros(shape=(self.p + 1, self.N))
        Q_mat = np.zeros(shape=(2, self.p + 1, self.N))
        for ii in range(2):
            idx = 0 if ii == 0 else -1
            # print(f"get_q_traj_ini_fin: p={self.p}, k={self.k}, idx={idx}, len(sol)={len(sol)}, type(sol)={type(sol)}")
            # print(self.p)
            ps_values = sol[idx, :].reshape(-1, 1)
            Xi = self.encode(ps_values)
            # np.flip so that the first row corresponds to the initial time
            Q_mat[ii, :, :] = np.flip(Xi[:, : self.N], axis=0)

        q_traj_ini = np.squeeze(Q_mat[0, :, :])
        q_traj_end = np.squeeze(Q_mat[1, :, :])

        return q_traj_ini, q_traj_end

if __name__ == "__main__":
    print("wola")