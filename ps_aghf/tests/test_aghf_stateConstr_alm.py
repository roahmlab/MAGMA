# unit test for augmented lagrangian state constraints

import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb
import aghf_pybind
from ps_aghf.aghf import ALMConstraintBuilder

class TestAghfAugmentedLagrangianStateConstraintsRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..","..")
        base_dir_urdf = os.path.join(os.path.dirname(__file__), "..")
        print(base_dir)
        
        # Load state constraints data
        fp_data_aghf_alm_states = os.path.join(base_dir, "alm_flow/tests/data_state_constraints_only_augLag_kandKcons.mat")  
        self.data = loadmat(fp_data_aghf_alm_states)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir_urdf, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        
        # Load test data 
        self.test_X = np.transpose(self.data["test_X"]).astype(dtype=np.double, order='F')      # [1000 × 4]
        self.test_Xd = np.transpose(self.data["test_Xd"]).astype(dtype=np.double, order='F')    # [1000 × 4]
        self.test_Xdd = np.transpose(self.data["test_Xdd"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # State constraint multipliers: 8 multipliers (4 states × 2 bounds)
        self.test_Mu = np.transpose(self.data["test_Mu"]).astype(dtype=np.double, order='F')    # [1000 × 8]
        
        # State limits: [4 × 1000] - limits change per sample
        self.test_X_min = self.data["test_X_min"].astype(dtype=np.double, order='F')  # [4 × 1000]
        self.test_X_max = self.data["test_X_max"].astype(dtype=np.double, order='F')  # [4 × 1000]
        
        self.test_k = self.data["test_k"][0][0]
        self.test_k_cons = self.data["test_k_cons"][0][0]
        self.expected_dMu_ds = np.transpose(self.data["test_dMu_ds"]).astype(dtype=np.double, order='F')  # [1000 × 8]
        
        # Expected results
        self.expected_aghf_rhs_x = np.transpose(self.data["AGHF_RHS_res"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # Generate faux D and D2 (placeholders)
        self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')

        # Placeholder endpoint conditions
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')

    def test_augmented_lagrangian_state_constraints_rhs(self):
        print("####### Running test_augmented_lagrangian_state_constraints_RHS")
        # Load variable parameters
        self.test_k_array = self.data["test_k"].flatten().astype(dtype=np.double, order='F')      # [1000]
        self.test_k_cons_array = self.data["test_k_cons"].flatten().astype(dtype=np.double, order='F')  # [1000]
        #self.test_c_cons_array = self.data["test_c_cons"].flatten().astype(dtype=np.double, order='F')  # [1000] - if variable
        
        #ipdb.set_trace()
        #print(f"Testing only {len(worst_samples)} worst samples: {worst_samples}")
        # Output arrays to collect results from all samples
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests)).astype(dtype=np.double, order='F')
        mat_dMu_ds = np.zeros(shape=(8, self.num_tests)).astype(dtype=np.double, order='F')  # 8 multipliers
        
        
        
        
        #---xxxxxxxxxxxxxxxxxxxx------
        for ii in range(self.num_tests):
            print(f"Processing sample {ii+1}/{self.num_tests}")

            # Extract parameters for this sample
            # CHANGED: Extract parameters per sample
            k = self.test_k_array[ii]           # Different k per sample
            k_cons = self.test_k_cons_array[ii] # Different k_cons per sample
            c_cons = 1e3  # You might want to load this from .mat file

            # Extract single sample data and reshape to [1 × n] format
            X = self.test_X[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')      # [1 × 4]
            Xd = self.test_Xd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 4]
            Xdd = self.test_Xdd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')  # [1 × 4]
            Mu = self.test_Mu[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 8] - multipliers for this sample

            # Extract state limits for this sample
            state_lower = self.test_X_min[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')  # [4 × 1]
            state_upper = self.test_X_max[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')  # [4 × 1]

            # Output arrays for single sample
            curr_dXi_ds = np.zeros(shape=(1, 4)).astype(dtype=np.double, order='F')
            curr_dMu_ds = np.zeros(shape=(1, 8)).astype(dtype=np.double, order='F')

            # Create wrapper for this sample
            # aghf_wrapper = aghf_pybind.AghfPybindWrapper(
            #     self.fp_urdf, k, self.j_type, self.D, self.D2, use_jacobian=False)
            
            # # Set up augmented Lagrangian state constraints for this sample
            # aghf_wrapper.set_activated_state_limits_ALM(state_lower, state_upper, c_cons, k_cons)
            
            # # Call augmented Lagrangian RHS computation for single sample
            # aghf_wrapper.compute_AGHF_RHS_ALM(
            #     X, Xd, Xdd, Mu,
            #     1,  # num_samples = 1
            #     self.X0_dX0_ddX0, self.Xf_dXf_ddXf, 
            #     curr_dXi_ds, curr_dMu_ds
            # )

            builder = ALMConstraintBuilder(
                fp_urdf=self.fp_urdf,
                k=k,
                j_type=self.j_type, 
                D=self.D,
                D2=self.D2,
                scaling=1.0,
                use_jacobian=False
            )
            constraints, total_count = (builder
                 .add_state_constraints(x_lower=state_lower,x_upper=state_upper,c_cons=c_cons,k_cons=k_cons)
                .build()
            )
            builder.aghf_wrapper.compute_AGHF_RHS_ALM(
                X, Xd, Xdd, Mu,
                1,  # num_samples = 1
                self.X0_dX0_ddX0, self.Xf_dXf_ddXf, 
                curr_dXi_ds, curr_dMu_ds
            )
            
            # Store results
            mat_dXi_ds[:, ii] = curr_dXi_ds.flatten()
            mat_dMu_ds[:, ii] = curr_dMu_ds.flatten()
        #----xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx   
        print(f"--------xxxxxxxxxx--------End of running tests-----xxxxxxxxxxxxx-------- \n")
        #ipdb.set_trace()
        # Compare with expected results
        expected_rhs_x = self.expected_aghf_rhs_x.T  # Transpose to [4 × 1000]
        expected_rhs_mu = self.expected_dMu_ds.T     # Transpose to [8 × 1000]

        # Test trajectory RHS
        diff = np.abs(mat_dXi_ds - expected_rhs_x)
        print(f"Max difference in trajectory RHS: {np.max(diff):.2e}")
        
        np.testing.assert_allclose(mat_dXi_ds, expected_rhs_x, rtol=1e-10, atol=1e-12)
        print("✓ Augmented Lagrangian state constraints RHS for the STATE test passed!")
        
        
        # Test multiplier RHS
        print("\n####### Testing Multiplier Dynamics (dμ/ds) for State Constraints")
    
        diff_mu = np.abs(mat_dMu_ds - expected_rhs_mu)
        rel_diff_mu = diff_mu / (np.abs(expected_rhs_mu) + 1e-15)
        
        print(f"Max absolute difference in multiplier rhs: {np.max(diff_mu):.8f}")
        print(f"Max relative difference in multiplier rhs: {np.max(rel_diff_mu):.8f}")
        # Find the true location of the max difference
        max_diff_location = np.unravel_index(np.argmax(diff_mu), diff_mu.shape)
        max_constraint_idx, max_sample_idx = max_diff_location

        print(f"True max difference location:")
        print(f"  Sample: {max_sample_idx}, Constraint: {max_constraint_idx}")
        print(f"  Expected: {expected_rhs_mu[max_constraint_idx, max_sample_idx]}")
        print(f"  Computed: {mat_dMu_ds[max_constraint_idx, max_sample_idx]}")
        print(f"  Difference: {diff_mu[max_constraint_idx, max_sample_idx]}")

        # Also check a few other large differences
        large_diff_indices = np.where(diff_mu > 0.01)
        print(f"\nAll large differences (>0.01):")
        for i in range(min(5, len(large_diff_indices[0]))):
            constraint_idx = large_diff_indices[0][i]
            sample_idx = large_diff_indices[1][i]
            print(f"  Sample {sample_idx}, Constraint {constraint_idx}:")
            print(f"    Expected: {expected_rhs_mu[constraint_idx, sample_idx]}")
            print(f"    Computed: {mat_dMu_ds[constraint_idx, sample_idx]}")
            print(f"    Difference: {diff_mu[constraint_idx, sample_idx]}")
        ipdb.set_trace()
        # Debug worst cases (same pattern as obstacles)
        flat_abs_diff = diff_mu.flatten()
        worst_abs_indices = np.argsort(-flat_abs_diff)[:10]

        print(f"\n=== TOP 10 WORST ABSOLUTE DIFFERENCES ===")
        for i, worst_idx in enumerate(worst_abs_indices):
            sample_idx = worst_idx // diff_mu.shape[0]  # Which sample (column)
            constraint_idx = worst_idx % diff_mu.shape[0]  # Which constraint (row)
            
            expected_val = expected_rhs_mu[constraint_idx, sample_idx]
            computed_val = mat_dMu_ds[constraint_idx, sample_idx]
            abs_diff = flat_abs_diff[worst_idx]
            rel_diff = abs_diff / (np.abs(expected_val) + 1e-15)
            
            print(f"{i+1:2d}. Sample {sample_idx:3d}, Constraint {constraint_idx}")
            print(f"    Expected: {expected_val:.10f}")
            print(f"    Computed: {computed_val:.10f}")
            print(f"    Abs diff: {abs_diff:.10f}")
            print(f"    Rel diff: {rel_diff:.6f}")
            print()
        
        np.testing.assert_allclose(mat_dMu_ds, expected_rhs_mu, rtol=1e-10, atol=1e-12)
        print("✓ Multiplier dynamics (dμ/ds) for state constraints test passed!")

if __name__ == "__main__":
    unittest.main()