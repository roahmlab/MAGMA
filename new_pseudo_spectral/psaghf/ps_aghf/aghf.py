from .cheb import Cheb
from .parameter_set import ParameterSetBase
from .parameter_set import ParameterSetWorld
from pybinding_lib import aghf_pybind

import numpy as np
import pinocchio as pin
import scipy.integrate as integrate

class Aghf(Cheb):
    def __init__(self, pset, print_debug=False, log_fn="log.txt", abs_tol_lagr=1e-10, rel_tol_lagr=1e-10):
        """
        pset: instance of ParameterSetBase
        print_debug: bool : True means to print debugging information and compute the lagrangian
        log_fn: string: which log file to print the output of the print statement
        abs_tol_lagr: float: absolute tolerance in the integration of the lagrangian
        rel_tol_lagr: float: relative tolerance in the integration of the lagrangian
        """
        super.__init__(p=pset.p, N=pset.N, X0=pset.X0, Xf=pset.Xf)
        self.model = pin.buildModelFromUrdf(pset.fp_urdf)
        self.dXi_ds = np.zeros(shape=(self.p+1, self.N), dtype=np.double, order='F')
        self.print_debug = print_debug
        self.k = pset.k
        self.fp_urdf = pset.fp_urdf
        self.j_type = pset.j_type
        self.aghf_wrapper = aghf_pybind.AghfPybindWrapper(self.fp_urdf, self.k, self.j_type)
        self.log_fn = log_fn
        self.abs_tol_lagr = abs_tol_lagr
        self.rel_tol_lagr = rel_tol_lagr

        # Initialize obstacles if received a pset that is of type ParameterSetWorld
        if isinstance(pset, ParameterSetWorld):
            if pset.num_obstacles > 0:
                self.aghf_wrapper.set_obstacles(pset.obstacles, pset.obs_tau)
        
    def rhs_pde_scikits(self, s, ps_values, d_ps_values_ds_sk):
        d_ps_values_ds = self.rhs_pde(s, ps_values)
        for ii in range( (self.p - 1) * 2 * self.N):
            d_ps_values_ds_sk[ii] = d_ps_values_ds[ii]

    def rhs_pde(self, s, ps_values):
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
        self.aghf_wrapper.update_NMT(Xi, dXi, ddXi, self.p + 1, self.dXi_ds)
        d_ps_values_ds = self.decode(self.dXi_ds)

        if self.print_debug:
            # means we compute the lagrangian and print stuff for all attempted steps
            integrand_lam = lambda t: self.integrand_action_functional(t, Xi, dXi)
            action_functional = integrate.quad(integrand_lam, self.cheb_t[-1], self.cheb_t[0],
                                               epsabs=self.abs_tol_lagr, 
                                               epsrel=self.rel_tol_lagr)[0]
            log_string = "s_value value: %f norm(dxds): %f Actional: %f" % (s, np.linalg.norm(d_ps_values_ds), action_functional)
            print(log_string)
            with open(self.log_fn, 'a') as log_file:
                print(log_string, file=log_file)            
        return d_ps_values_ds
    
    def integrand_action_functional(self, t, Xi, dXi):
        # NOTE: In the future this will be computed in c++.
        """
        Computes the lagrangian for any t
        Args:
            t: 
            Xi: np.ndarray: ( (p+1) , 2 * N): 
            dXi: np.ndarray: ( (p+1) , 2 * N): time derivative of Xi
        """
        base_time = self.q_func(t).squeeze()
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

if __name__ == "__main__":
    print("wola")