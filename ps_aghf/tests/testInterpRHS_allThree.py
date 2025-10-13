# unit test for augmented lagrangian sphere, input and state

import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb
import aghf_pybind
from ps_aghf.aghf import ALMConstraintBuilder

import warnings

# To ignore all DeprecationWarnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

# To ignore all warnings
warnings.filterwarnings("ignore") 

class TestAghfAugmentedLagrangianObstaclesRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..","..")
        base_dir_urdf = os.path.join(os.path.dirname(__file__), "..")
        print(base_dir)
        
        # Load obstacle-specific data
        fp_data_aghf_alm_obstacles = os.path.join(base_dir, "alm_flow/tests/data_interp_all_constraints.mat")  
        self.data = loadmat(fp_data_aghf_alm_obstacles)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir_urdf, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        
        # Load test data 
        self.test_X = np.transpose(self.data["test_X"]).astype(dtype=np.double, order='F')      # [1000 × 4]
        self.test_Xd = np.transpose(self.data["test_Xd"]).astype(dtype=np.double, order='F')    # [1000 × 4]
        self.test_Xdd = np.transpose(self.data["test_Xdd"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # Obstacle-specific multipliers (size depends on num_obstacles * num_frames)
        self.test_Mu = np.transpose(self.data["test_Mu_cheby"]).astype(dtype=np.double, order='F')    # [1000 × num_constraints]
        self.test_Mu_interp = np.transpose(self.data["test_Mu_interp"]).astype(dtype=np.double, order='F') 
        #test_obs_raw = self.data["test_Obs"].astype(dtype=np.double, order='F')  # [4 × 1000]
        # Obstacle information: [x, y, z, radius] for each obstacle
        self.obstacles_info = self.data["test_Obs"].astype(dtype=np.double, order='F')  
        self.test_Umax = np.transpose(self.data["test_Umax"]).astype(dtype=np.double, order='F')
        self.test_k = self.data["test_k"]
        self.test_k_cons = self.data["test_k_cons"]
        self.expected_dMu_ds = np.transpose(self.data["test_dMu_ds"]).astype(dtype=np.double, order='F')# there should be 14 of them, 14 x 1000
        self.test_X_min = self.data["test_X_min"].astype(dtype=np.double, order='F')  # [4 × 1000]
        self.test_X_max = self.data["test_X_max"].astype(dtype=np.double, order='F')  # [4 × 1000]
        # Expected results
        self.expected_aghf_rhs_x = np.transpose(self.data["AGHF_RHS_res"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # Generate faux D and D2 (placeholders)
        self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')

        # Placeholder endpoint conditions
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')

    def test_augmented_lagrangian_obstacles_rhs(self):
        print("####### Running test_augmented_lagrangian_obstacles_RHS")
        # Output arrays to collect results from all samples
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests)).astype(dtype=np.double, order='F')
        mat_dMu_ds = np.zeros(shape=(14, self.num_tests)).astype(dtype=np.double, order='F')  # 2 frames for double pendulum
        for ii in range(self.num_tests):
            print(f"Processing sample {ii+1}/{self.num_tests}")
            #ipdb.set_trace()
            # Extract parameters for this sample
            k = self.test_k[:,ii]
            k_cons = self.test_k_cons[:,ii]
            c_cons = 1e3

            # Extract single sample data and reshape to [1 × n] format
            X = self.test_X[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')      # [1 × 4]
            Xd = self.test_Xd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 4]
            Xdd = self.test_Xdd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')  # [1 × 4]
            Mu = self.test_Mu[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 2] - multipliers for this sample
            Mu_interp = self.test_Mu_interp[ii, :].reshape(1, -1).astype(dtype=np.double, order='F') 
            u_max = self.test_Umax[0, :].reshape(-1, 1).astype(dtype=np.double, order='F')  # [2×1]
            u_min = (-1) * u_max  # Symmetric bounds
            state_lower = self.test_X_min[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')  # [4 × 1]
            state_upper = self.test_X_max[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')  # [4 × 1]
            # Extract obstacle for this sample - test_Obs is [4 × 1000]
            obstacles = self.data["test_Obs"][:, ii].reshape(1, -1).astype(dtype=np.double, order='F')  # [1 × 4]

            # Output arrays for single sample
            curr_dXi_ds = np.zeros(shape=(1, 4)).astype(dtype=np.double, order='F')
            curr_dMu_ds = np.zeros(shape=(1, 14)).astype(dtype=np.double, order='F') #14 constraints
            
            # Create wrapper for this sample
            
            
            # Set up augmented Lagrangian obstacle constraints for this samplecd
            builder = ALMConstraintBuilder(
                fp_urdf=self.fp_urdf,
                k=k,
                j_type=self.j_type, 
                D=self.D,
                D2=self.D2,
                scaling=1.0,
                use_jacobian=False
            )
            # Build your constraints
            # constraints, total_count = (builder
            #     .add_input_constraints(
            #         u_lower=u_min, 
            #         u_upper=u_max, 
            #         c_cons=c_cons, 
            #         k_cons=k_cons
            #     )
            #     .add_obstacle_constraints(
            #         obstacles_info=obstacles,  # [x, y, z, radius]
            #         c_cons=c_cons,
            #         k_cons=k_cons
            #     )
            #     .add_state_constraints(x_lower=state_lower,x_upper=state_upper,c_cons=c_cons,k_cons=k_cons)
            #     .build()
            # )
            constraints, total_count = (builder
                
                .add_state_constraints(x_lower=state_lower,x_upper=state_upper,c_cons=c_cons,k_cons=k_cons)
                .add_input_constraints(
                    u_lower=u_min, 
                    u_upper=u_max, 
                    c_cons=c_cons, 
                    k_cons=k_cons
                )
                .add_obstacle_constraints(
                    obstacles_info=obstacles,  # [x, y, z, radius]
                    c_cons=c_cons,
                    k_cons=k_cons
                )
                .build()
            )
            
            
            num_samples = 1
            n_interpolation = 5
            n_cheby_constraints = n_interpolate * 
            builder.aghf_wrapper.set_n_interpolation(n_interpolation=n_interpolation)
            builder.aghf_wrapper.compute_AGHF_RHS_ALM(
                X, Xd, Xdd, Mu,
                1,  # num_samples = 1
                self.X0_dX0_ddX0, self.Xf_dXf_ddXf, 
                curr_dXi_ds, curr_dMu_ds
            )
            # Compute Chebyshev RHS
            dXi_ds = np.zeros((num_samples, 4), order='F')
            dMu_cheby_ds = np.zeros((num_samples, n_cheby_constraints), order='F')

            builder.aghf_wrapper.compute_AGHF_RHS_ALM(
                X, Xd, Xdd, Mu,
                num_samples, X0, Xf,
                dXi_ds, dMu_cheby_ds
            )

            # Add interpolation contribution
            dMu_interp_ds = np.zeros((n_interpolation, n_interp_constraints), order='F')

            builder.aghf_wrapper.compute_AGHF_RHS_ALM_Interpolation(
                X, Xd, Xdd, Mu_interp,
                num_samples, X0, Xf,
                dXi_ds,  # Modified in-place!
                dMu_interp_ds
            )

            
            # Store results
            mat_dXi_ds[:, ii] = curr_dXi_ds.flatten()
            mat_dMu_ds[:, ii] = curr_dMu_ds.flatten()
            #ipdb.set_trace()
            
        print(f"--------xxxxxxxxxx--------End of running tests-----xxxxxxxxxxxxx-------- \n")
        expected_rhs_x = self.expected_aghf_rhs_x.T  # Transpose to [4 × 1000]
        expected_rhs_mu = self.expected_dMu_ds.T     # Transpose to [14 × 1000]

        # Test trajectory RHS
        diff = np.abs(mat_dXi_ds - expected_rhs_x)
        print(f"Max difference in trajectory RHS: {np.max(diff):.2e}")
        # Find the worst 10 offenders for state RHS (dXi_ds)
        flat_abs_diff_x = diff.flatten(order="F")
        rel_diff_x = flat_abs_diff_x / (np.abs(expected_rhs_x.flatten()) + 1e-15)

        worst_abs_indices_x = np.argsort(-flat_abs_diff_x)[:10]

        print(f"\n=== TOP 10 WORST ABSOLUTE DIFFERENCES IN TRAJECTORY RHS (dXi/ds) ===")
        for i, worst_idx in enumerate(worst_abs_indices_x):
            state_idx = worst_idx % diff.shape[0]   # Which state (0 to 3)
            sample_idx = worst_idx // diff.shape[0] # Which sample (column index)

            expected_val = expected_rhs_x[state_idx, sample_idx]
            computed_val = mat_dXi_ds[state_idx, sample_idx]
            abs_diff = flat_abs_diff_x[worst_idx]
            rel_diff = rel_diff_x[worst_idx]
            
            print(f"{i+1:2d}. Sample {sample_idx:3d}, State {state_idx}")
            print(f"    Expected: {repr(expected_val)}")
            print(f"    Computed: {repr(computed_val)}")
            print(f"    Abs diff: {abs_diff:.10f}")
            print(f"    Rel diff: {rel_diff:.6f}")
            print()

        ipdb.set_trace()
        np.testing.assert_allclose(mat_dXi_ds, expected_rhs_x, rtol=1e-10, atol=1e-12)

        print("✓ Augmented Lagrangian obstacles RHS for the STATE test passed!")
        print("\n####### Testing Multiplier Dynamics (dμ/ds) for Obstacles")
    
        diff_mu = np.abs(mat_dMu_ds - expected_rhs_mu)
        rel_diff_mu = diff_mu / (np.abs(expected_rhs_mu) + 1e-15)
        
        print(f"Max absolute difference in multiplier rhs: {np.max(diff_mu):.8f}")
        print(f"Max relative difference in multiplier rhs: {np.max(rel_diff_mu):.8f}")

        # Find the worst 10 offenders
        flat_abs_diff = diff_mu.flatten()
        flat_rel_diff = rel_diff_mu.flatten()
        
        # Get indices of worst absolute differences
        worst_abs_indices = np.argsort(-flat_abs_diff)[:10]

        # print(f"\n=== TOP 10 WORST ABSOLUTE DIFFERENCES ===")
        # for i, worst_idx in enumerate(worst_abs_indices):
        #     sample_idx = worst_idx // diff_mu.shape[0]  # Which sample (column)
        #     constraint_idx = worst_idx % diff_mu.shape[0]  # Which constraint (row)
            
        #     expected_val = expected_rhs_mu[constraint_idx, sample_idx]
        #     computed_val = mat_dMu_ds[constraint_idx, sample_idx]
        #     abs_diff = flat_abs_diff[worst_idx]
        #     rel_diff = flat_rel_diff[worst_idx]
            
        #     print(f"{i+1:2d}. Sample {sample_idx:3d}, Constraint {constraint_idx}")
        #     print(f"    Expected: {expected_val:.10f}")
        #     print(f"    Computed: {computed_val:.10f}")
        #     print(f"    Abs diff: {abs_diff:.10f}")
        #     print(f"    Rel diff: {rel_diff:.6f}")
        #     print()
        # Test multiplier RHS
        diff_mu = np.abs(mat_dMu_ds - expected_rhs_mu)
        #print(f"Max difference in multiplier RHS: {np.max(diff_mu):.2e}")
        
        np.testing.assert_allclose(mat_dMu_ds, expected_rhs_mu, rtol=1e-10, atol=1e-12)
        print("✓ Multiplier dynamics (dμ/ds) for obstacles test passed!")

    
        
        
        

if __name__ == "__main__":
    unittest.main()