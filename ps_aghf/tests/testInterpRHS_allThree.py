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
        fp_data_aghf_alm_obstacles = os.path.join(base_dir, "alm_flow/tests/data_interp_all_constraints_pleasework.mat")  
        self.data = loadmat(fp_data_aghf_alm_obstacles)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir_urdf, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        
        # Load test data 
        self.test_X = np.transpose(self.data["test_X_mat"]).astype(dtype=np.double, order='F')      # [1000 × 4]
        self.test_Xd = np.transpose(self.data["test_Xd_mat"]).astype(dtype=np.double, order='F')    # [1000 × 4]
        self.test_Xdd = np.transpose(self.data["test_Xdd_mat"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # Obstacle-specific multipliers (size depends on num_obstacles * num_frames)
        self.test_Mu = np.transpose(self.data["test_Mu_cheby"]).astype(dtype=np.double, order='F')    # [1000 × num_constraints]
        self.test_Mu_interp = np.transpose(self.data["test_Mu_interp"]).astype(dtype=np.double, order='F') 
        #test_obs_raw = self.data["test_Obs"].astype(dtype=np.double, order='F')  # [4 × 1000]
        # Obstacle information: [x, y, z, radius] for each obstacle
        self.obstacles_info = self.data["test_Obs"].astype(dtype=np.double, order='F')  
        self.test_Umax = np.transpose(self.data["test_Umax"]).astype(dtype=np.double, order='F')
        #self.test_k = self.data["test_k"]
        #self.test_k_cons = self.data["test_k_cons"]
        #self.expected_dMu_ds = np.transpose(self.data["test_dMu_ds_cheby"]).astype(dtype=np.double, order='F')# there should be 14 of them, 14 x 1000
        self.test_X_min = self.data["test_X_min"].astype(dtype=np.double, order='F')  # [4 × 1000]
        self.test_X_max = self.data["test_X_max"].astype(dtype=np.double, order='F')  # [4 × 1000]
        # Expected results
        #self.expected_aghf_rhs_x = np.transpose(self.data["AGHF_RHS_res"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # Generate faux D and D2 (placeholders)
        self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')

        # # Placeholder endpoint conditions
        # self.X0_dX0_ddX0 = np.zeros(shape=(3, 4)).astype(dtype=np.double, order='F')
        # self.Xf_dXf_ddXf = np.zeros(shape=(3, 4)).astype(dtype=np.double, order='F')

        self.X0_dX0_ddX0 = np.zeros(shape=(self.num_tests, 3, self.N * 2)).astype(dtype=np.double, order='F')
        # self.X0_dX0_ddX0 = np.vstack((self.test_X[-1, :], self.test_Xd[-1, :], self.test_Xdd[-1, :]))
        self.X0_dX0_ddX0[:, 0, :] = self.test_X[:, -1, :]
        self.X0_dX0_ddX0[:, 1, :] = self.test_Xd[:, -1, :]
        self.X0_dX0_ddX0[:, 2, :] = self.test_Xdd[:, -1, :]
        self.Xf_dXf_ddXf = np.zeros(shape=(self.num_tests, 3, self.N * 2)).astype(dtype=np.double, order='F')
        # self.Xf_dXf_ddXf = np.vstack((self.test_X[0, :], self.test_Xd[0, :], self.test_Xdd[0, :]))
        self.Xf_dXf_ddXf[:, 0, :] = self.test_X[:, 0, :]
        self.Xf_dXf_ddXf[:, 1, :] = self.test_Xd[:, 0, :]
        self.Xf_dXf_ddXf[:, 2, :] = self.test_Xdd[:, 0, :]

    def test_augmented_lagrangian_obstacles_rhs(self):
        print("####### Running test_augmented_lagrangian_obstacles_RHS")

        # Get dimensions from data
        p = int(self.data["p"][0][0])  # Polynomial degree (e.g., 3)

        n_interpolation = int(self.data["n_interpolate"][0][0])  # Should be 5
        n_cheby_constraints = 14  # state(8) + input(4) + obstacle(2)
        n_interp_constraints_per_point = 14  # Same as Chebyshev
        n_interp_constraints_total = n_interpolation * n_interp_constraints_per_point  # 5 × 14 = 70
        num_interior_nodes = p - 1
        
        print(f"n_interpolation: {n_interpolation}")
        print(f"n_cheby_constraints: {n_cheby_constraints}")
        print(f"n_interp_constraints_total: {n_interp_constraints_total}")
        # Output arrays to collect results from all samples
        mat_dXi_ds = np.zeros(shape=(4, num_interior_nodes, self.num_tests)).astype(dtype=np.double, order='F')  # [4 × 2 × 1000]
        mat_dMu_cheby_ds = np.zeros(shape=(14, num_interior_nodes, self.num_tests)).astype(dtype=np.double, order='F')  # [14 × 2 × 1000]
        mat_dMu_interp_ds = np.zeros(shape=(70, self.num_tests)).astype(dtype=np.double, order='F')  # [70 × 1000]
        expected_rhs_x = self.data["AGHF_RHS_total_res"][:, 1:p, :]  # [4 × 2 × 1000]
        #expected_rhs_mu_cheby_full = self.data["test_dMu_ds_cheby"][:, 1:p, :]  # [14 × (p-1) × 1000]
        expected_rhs_mu_cheby = self.data["test_dMu_ds_cheby"][:, 1:p, :]
        
        expected_rhs_mu_interp = self.data["test_dMu_ds_interp"].astype(dtype=np.double, order='F')  # [70 × 1000]

        for ii in range(self.num_tests):
            print(f"Processing sample {ii+1}/{self.num_tests}")
            #ipdb.set_trace()
            # Extract parameters for this sample
            k = self.data["test_k_df"][:, ii]  # Note: test_k_df not test_k
            k_cons = self.data["test_k_cons"][:, ii]
            c_cons = self.data["test_c_cons"][:, ii][0]

            # Extract single sample data and reshape to [1 × n] format
            # X_mat has shape (p+1) × 2*nv = 4 × 4
            X_mat_sample = self.data["test_X_mat"][:, :, ii]  # [4 × 4]
            Xd_mat_sample = self.data["test_Xd_mat"][:, :, ii]  # [4 × 4]
            Xdd_mat_sample = self.data["test_Xdd_mat"][:, :, ii]  # [4 × 4]
            print(f"X_mat_sample shape: {X_mat_sample.shape}")
            
            # Extract INTERIOR nodes only (rows 1 to p-1, excluding boundaries)
            # X_mat structure: [xf; x_interior; x0]
            # For p=3: row 0=xf, rows 1-2=interior, row 3=x0
            X = X_mat_sample[1:p, :].astype(dtype=np.double, order='F')  # [(p-1) × 4]
            Xd = Xd_mat_sample[1:p, :].astype(dtype=np.double, order='F')  # [(p-1) × 4]
            Xdd = Xdd_mat_sample[1:p, :].astype(dtype=np.double, order='F') 
            # X0_dX0_ddX0 = self.X0_dX0_ddX0[ii, :, :].astype(dtype=np.double, order='F')
            # Xf_dXf_ddXf = self.Xf_dXf_ddXf[ii, :, :].astype(dtype=np.double, order='F')
            # print(f"X0_dX0_ddX0 shape: {X0_dX0_ddX0.shape}")  # Should be (3, 4)
            # print(f"X0_dX0_ddX0[0,:] (x0): {X0_dX0_ddX0[0, :]}")  # Should be [1.4401, 0.8295, 1.6837, 3.9699]

            # print(f"Xf_dXf_ddXf shape: {Xf_dXf_ddXf.shape}")  # Should be (3, 4)
            # print(f"Xf_dXf_ddXf[0,:] (xf): {Xf_dXf_ddXf[0, :]}")  # Should be [0.5692, 1.5329, 2.2847, 3.9272]

            X0_dX0_ddX0 = np.zeros((3, 4), dtype=np.double, order='F')
            X0_dX0_ddX0[0, :] = X_mat_sample[-1, :]  # x0
            X0_dX0_ddX0[1, :] = Xd_mat_sample[-1, :]
            X0_dX0_ddX0[2, :] = Xdd_mat_sample[-1, :]

            Xf_dXf_ddXf = np.zeros((3, 4), dtype=np.double, order='F')
            Xf_dXf_ddXf[0, :] = X_mat_sample[0, :]  # xf
            Xf_dXf_ddXf[1, :] = Xd_mat_sample[0, :]
            Xf_dXf_ddXf[2, :] = Xdd_mat_sample[0, :]
            # print(f"X shape after extraction: {X.shape}")  # Should be (2, 4)
            # print(f"X size: {X.size}")  # Should be 8
            

            #Mu = self.test_Mu[ii, :].reshape(1, -1).astype(dtype=np.double, order='F') 

            Mu_cheby_sample = self.data["test_Mu_cheby"][:, 1:p, ii]  # [14 × (p-1)]
            Mu_cheby = Mu_cheby_sample.T.astype(dtype=np.double, order='F')

            
            # Mu_interp - reshape from [70 × 1000] to [5 × 14]
            Mu_interp_flat = self.data["test_Mu_interp"][:, ii]  # [70]
            Mu_interp = Mu_interp_flat.reshape(n_interpolation, n_interp_constraints_per_point).astype(dtype=np.double, order='F')  # [5 × 14]
            



            u_max = self.test_Umax[0, :].reshape(-1, 1).astype(dtype=np.double, order='F')  # [2×1]
            u_min = (-1) * u_max  # Symmetric bounds
            state_lower = self.test_X_min[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')  # [4 × 1]
            state_upper = self.test_X_max[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')  # [4 × 1]
            # Extract obstacle for this sample - test_Obs is [4 × 1000]
            obstacles = self.data["test_Obs"][:, ii].reshape(1, -1).astype(dtype=np.double, order='F')  # [1 × 4]

            builder = ALMConstraintBuilder(
                fp_urdf=self.fp_urdf,
                k=k,
                j_type=self.j_type, 
                D=self.D,
                D2=self.D2,
                scaling=1.0,
                use_jacobian=False
            )

            # Output arrays for single sample
            curr_dXi_ds = np.zeros(shape=(1, 4)).astype(dtype=np.double, order='F')
            curr_dMu_ds = np.zeros(shape=(1, 14)).astype(dtype=np.double, order='F') #14 constraints
            
            # Create wrapper for this sample
            
            
            # Set up augmented Lagrangian obstacle constraints for this samplecd
            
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
                .add_obstacle_constraints(
                    obstacles_info=obstacles,  # [x, y, z, radius]
                    c_cons=c_cons,
                    k_cons=k_cons
                )
                .add_input_constraints(
                    u_lower=u_min, 
                    u_upper=u_max, 
                    c_cons=c_cons, 
                    k_cons=k_cons
                )
                .add_state_constraints(x_lower=state_lower,x_upper=state_upper,c_cons=c_cons,k_cons=k_cons)
                .build()
            )
            
            # if (ii % 5 == 0):
            #     ipdb.set_trace()
            
            builder.aghf_wrapper.set_n_interpolation(n_interpolation)
          
            # Compute Chebyshev RHS
            num_samples = p - 1
            dXi_ds = np.zeros((num_samples, 4), order='F')
            dMu_cheby_ds = np.zeros((num_samples, n_cheby_constraints), order='F')

            builder.aghf_wrapper.compute_AGHF_RHS_ALM(
                X, Xd, Xdd, Mu_cheby,
                num_samples, X0_dX0_ddX0, Xf_dXf_ddXf,
                dXi_ds, dMu_cheby_ds
            )

            # Add interpolation contribution
            dMu_interp_ds = np.zeros((n_interpolation, n_interp_constraints_per_point), order='F')
            dXi_ds_cheby_only  = dXi_ds.copy()
            print(f"\n=== Sample {ii} Debug Info ===")
            print(f"Chebyshev-only RHS magnitude: {np.max(np.abs(dXi_ds_cheby_only)):.2e}")
            builder.aghf_wrapper.compute_AGHF_RHS_ALM_Interpolation(
                X, Xd, Xdd, Mu_interp,
                num_samples, X0_dX0_ddX0,Xf_dXf_ddXf,
                dXi_ds,  # Modified in-place!
                dMu_interp_ds
            )

            # Check what changed
            delta_cpp = dXi_ds - dXi_ds_cheby_only
            print(f"C++ interpolation contribution: {np.max(np.abs(delta_cpp)):.2e}")
            print(f"C++ combined magnitude: {np.max(np.abs(dXi_ds)):.2e}")


            # What MATLAB expects
            expected_total = expected_rhs_x[:, :, ii]  # [4 × 2]
            expected_cheby_only = self.data["AGHF_RHS_cheby_res"][:, 1:p, ii]  # [4 × 2]
            expected_interp_contrib = expected_total - expected_cheby_only  # [4 × 2]

            print(f"MATLAB expected interpolation contribution: {np.max(np.abs(expected_interp_contrib)):.2e}")
            print(f"MATLAB expected combined: {np.max(np.abs(expected_total)):.2e}")

            # Compare contributions
            contrib_diff = np.abs(delta_cpp - expected_interp_contrib.T)  # Note: may need transpose
            print(f"Difference in interpolation contribution: {np.max(contrib_diff):.2e}")

            # Sign check
            if np.max(np.abs(delta_cpp)) > 1e-6:
                sign_correlation = np.corrcoef(delta_cpp.flatten(), expected_interp_contrib.T.flatten())[0,1]
                print(f"Sign correlation: {sign_correlation:.3f} (1.0=correct, -1.0=wrong sign)")

            
            # Store results
            
            mat_dXi_ds[:, :, ii] = dXi_ds.T  # [2×4] -> [4×2]
            mat_dMu_cheby_ds[:, :, ii] = dMu_cheby_ds.T  # [2×14] -> [14×2]
            mat_dMu_interp_ds[:, ii] = dMu_interp_ds.flatten(order='C')
            # print("\n=== dMu_interp_ds structure (test 0) ===")
            # print(f"Shape: {dMu_interp_ds.shape}")  # Should be (5, 14)
            # print(f"Row 0 (interp point 0): {dMu_interp_ds[0, :]}")
            # print(f"Row 1 (interp point 1): {dMu_interp_ds[1, :]}")

            # print("\nAfter flattening with order='F':")
            # flat_F = dMu_interp_ds.flatten(order='F')
            # print(f"First 14: {flat_F[:14]}")
            # print(f"Next 14: {flat_F[14:28]}")

            # print("\nAfter flattening with order='C':")
            # flat_C = dMu_interp_ds.flatten(order='C')
            # print(f"First 14: {flat_C[:14]}")
            # print(f"Next 14: {flat_C[14:28]}")

            # print("\nExpected from MATLAB (first 28):")
            # print(expected_rhs_mu_interp[:28, 0])
            
            
            
            
            
        print(f"--------xxxxxxxxxx--------End of running tests-----xxxxxxxxxxxxx-------- \n")
        print(f"--------xxxxxxxxxx--------End of running tests-----xxxxxxxxxxxxx-------- \n")
    
        # Load expected results - use TOTAL (cheby + interp combined)
        # expected_rhs_x_full = self.data["AGHF_RHS_total_res"][:, 1:p, :]  # [4 × (p-1) × 1000]
        # expected_rhs_x = expected_rhs_x_full[:, 0, :].astype(dtype=np.double, order='F')  # [4 × 1000] - first interior node
        expected_rhs_x = self.data["AGHF_RHS_total_res"][:, 1:p, :]  # [4 × 2 × 1000]
        #expected_rhs_mu_cheby_full = self.data["test_dMu_ds_cheby"][:, 1:p, :]  # [14 × (p-1) × 1000]
        expected_rhs_mu_cheby = self.data["test_dMu_ds_cheby"][:, 1:p, :]
        
        expected_rhs_mu_interp = self.data["test_dMu_ds_interp"].astype(dtype=np.double, order='F')  # [70 × 1000]
        #expected_rhs_x = self.data["AGHF_RHS_cheby_res"][:, 1:p, :]  # [4 × 2 × 1000]

        # Test trajectory RHSc
        
        print("\n####### Testing Combined Trajectory RHS (dXi/ds)")
        diff = np.abs(mat_dXi_ds - expected_rhs_x)
        print(f"Max absolute difference in trajectory RHS: {np.max(diff):.2e}")

        diff2 = np.abs(mat_dMu_cheby_ds - expected_rhs_mu_cheby)

        diff3 = np.abs(mat_dMu_interp_ds - expected_rhs_mu_interp)
        ipdb.set_trace()
        # if np.max(diff) > 1e-10:
        #     flat_abs_diff_x = diff.flatten(order="F")
        #     worst_abs_indices_x = np.argsort(-flat_abs_diff_x)[:5]
            
        #     print(f"\n=== TOP 5 WORST ABSOLUTE DIFFERENCES ===")
        #     for i, worst_idx in enumerate(worst_abs_indices_x):
        #         state_idx = worst_idx % diff.shape[0]
        #         sample_idx = worst_idx // diff.shape[0]
                
        #         expected_val = expected_rhs_x[state_idx, sample_idx]
        #         computed_val = mat_dXi_ds[state_idx, sample_idx]
        #         abs_diff = flat_abs_diff_x[worst_idx]
                
        #         print(f"{i+1}. Sample {sample_idx:3d}, State {state_idx}")
        #         print(f"   Expected: {expected_val:.10e}")
        #         print(f"   Computed: {computed_val:.10e}")
        #         print(f"   Abs diff: {abs_diff:.10e}\n")
        
        np.testing.assert_allclose(mat_dXi_ds, expected_rhs_x, rtol=1e-10, atol=1e-12)
        print("✓ Combined trajectory RHS test passed!")
        
        # Test multipliers (similar structure)
        print("\n####### Testing Chebyshev Multiplier Dynamics")
        diff_mu_cheby = np.abs(mat_dMu_cheby_ds - expected_rhs_mu_cheby)
        print(f"Max absolute difference: {np.max(diff_mu_cheby):.2e}")
        np.testing.assert_allclose(mat_dMu_cheby_ds, expected_rhs_mu_cheby, rtol=1e-10, atol=1e-12)
        print("✓ Chebyshev multiplier test passed!")


        print("\n####### ANALYZING Interpolation Multiplier Dynamics")
        diff_mu_interp = np.abs(mat_dMu_interp_ds - expected_rhs_mu_interp)
        print(f"Max absolute difference: {np.max(diff_mu_interp):.2e}")

        if np.max(diff_mu_interp) > 1e-10:
            flat_abs_diff_mu_interp = diff_mu_interp.flatten(order="F")
            worst_abs_indices_mu_interp = np.argsort(-flat_abs_diff_mu_interp)[:10]
            
            print(f"\n=== TOP 10 WORST ABSOLUTE DIFFERENCES (Interpolation Multipliers) ===")
            for i, worst_idx in enumerate(worst_abs_indices_mu_interp):
                # mat_dMu_interp_ds is [70 × 1000]
                constraint_idx = worst_idx % diff_mu_interp.shape[0]  # Which of 70 constraints
                sample_idx = worst_idx // diff_mu_interp.shape[0]      # Which sample
                
                expected_val = expected_rhs_mu_interp[constraint_idx, sample_idx]
                computed_val = mat_dMu_interp_ds[constraint_idx, sample_idx]
                abs_diff = flat_abs_diff_mu_interp[worst_idx]
                
                # Decode which interpolation point and constraint type
                interp_point = constraint_idx // 14  # 0-4 (5 interpolation points)
                constraint_type = constraint_idx % 14  # 0-13 (14 constraint types)
                
                print(f"{i+1}. Sample {sample_idx:4d}, Interp Point {interp_point}, Constraint {constraint_type:2d}")
                print(f"   Expected: {expected_val:+.10e}")
                print(f"   Computed: {computed_val:+.10e}")
                print(f"   Abs diff: {abs_diff:.10e}")
                if abs(expected_val) > 1e-15:
                    rel_error = abs_diff / abs(expected_val)
                    print(f"   Rel err:  {rel_error:.10e}")
                print()
        print("\n####### Testing Interpolation Multiplier Dynamics")
        diff_mu_interp = np.abs(mat_dMu_interp_ds - expected_rhs_mu_interp)
        print(f"Max absolute difference: {np.max(diff_mu_interp):.2e}")
        np.testing.assert_allclose(mat_dMu_interp_ds, expected_rhs_mu_interp, rtol=1e-10, atol=1e-12)
        print("✓ Interpolation multiplier test passed!")
        
        print("\n✓✓✓ ALL TESTS PASSED! ✓✓✓")
        

    
        
        
        

if __name__ == "__main__":
    unittest.main()