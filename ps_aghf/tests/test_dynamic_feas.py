# unit test for augmented lagrangian dynamics feasibility

import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb
import aghf_pybind
from ps_aghf.aghf import ALMConstraintBuilder

class TestAghfAugmentedLagrangianDynamicsFeasibilityRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..","..")
        base_dir_urdf = os.path.join(os.path.dirname(__file__), "..")
        print(base_dir)
        
        # Load dynamics feasibility data
        fp_data_aghf_alm = os.path.join(base_dir, "alm_flow/tests/data_dynamics_feasibility_tests.mat")  
        self.data = loadmat(fp_data_aghf_alm)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir_urdf, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        
        # Load test data 
        self.test_X = np.transpose(self.data["test_X"]).astype(dtype=np.double, order='F')      # [1000 × 4]
        self.test_Xd = np.transpose(self.data["test_Xd"]).astype(dtype=np.double, order='F')    # [1000 × 4]
        self.test_Xdd = np.transpose(self.data["test_Xdd"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # Dynamics feasibility multipliers (2 constraints for 2-link system)
        self.test_Mu = np.transpose(self.data["test_Mu"]).astype(dtype=np.double, order='F')    # [1000 × 2]
        
        # Parameters
        self.test_k = self.data["test_k"]           # [1 × 1000]
        self.test_k_cons = self.data["test_k_cons"] # [1 × 1000]
        self.test_scaling = float(self.data["test_scaling"][0][0])  # scalar
        
        # Expected results
        self.expected_aghf_rhs_x = np.transpose(self.data["sym_rhs_res"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        self.expected_dMu_ds = np.transpose(self.data["test_dMu_ds"]).astype(dtype=np.double, order='F')      # [1000 × 2]
        
        # Constraint values for validation
        self.test_ceq_vals = np.transpose(self.data["test_ceq_vals"]).astype(dtype=np.double, order='F')      # [1000 × 2]
        self.test_u_c_vals = np.transpose(self.data["test_u_c_vals"]).astype(dtype=np.double, order='F')      # [1000 × 2]
        self.test_u_ci_vals = np.transpose(self.data["test_u_ci_vals"]).astype(dtype=np.double, order='F')    # [1000 × 2]
        
        # Generate faux D and D2 (placeholders)
        self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')

        # Placeholder endpoint conditions
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')

    
        
       

    def test_augmented_lagrangian_dynamics_feasibility_rhs(self):
        print("####### Running test_augmented_lagrangian_dynamics_feasibility_RHS")
        
        # Output arrays to collect results from all samples
        mat_dXi_ds = np.zeros(shape=(4, self.num_tests)).astype(dtype=np.double, order='F')
        mat_dMu_ds = np.zeros(shape=(2, self.num_tests)).astype(dtype=np.double, order='F')
        
        for ii in range(self.num_tests):
            if (ii + 1) % 100 == 0:
                print(f"Processing sample {ii+1}/{self.num_tests}")
            
            # Extract parameters for this sample
            k = self.test_k[:, ii]
            k_cons = self.test_k_cons[:, ii] #SERVES NO PURPOSE!

            # Extract single sample data and reshape to [1 × n] format
            X = self.test_X[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')      # [1 × 4]
            Xd = self.test_Xd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 4]
            Xdd = self.test_Xdd[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')  # [1 × 4]
            Mu = self.test_Mu[ii, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 2]

            # Output arrays for single sample
            curr_dXi_ds = np.zeros(shape=(1, 4)).astype(dtype=np.double, order='F')
            curr_dMu_ds = np.zeros(shape=(1, 2)).astype(dtype=np.double, order='F')

            # Create builder with dynamics feasibility constraints
            builder = ALMConstraintBuilder(
                fp_urdf=self.fp_urdf,
                k=k,
                j_type=self.j_type, 
                D=self.D,
                D2=self.D2,
                scaling=self.test_scaling,
                use_jacobian=False
            )
            

            c_cons = 1e3
            
            # Initialize with empty obstacles (2 constraints for dynamics feasibility)
            # [x, y, z, radius] - we need placeholders that won't affect dynamics
            empty_obstacles = np.array([[0.0, 0.0, 0.0, 0.0]]).astype(dtype=np.double, order='F')  # [1 × 4]
            
            # Build with empty obstacle constraints as placeholder
            constraints, total_count = (builder
                .add_DF_constraint(k)
                .build()
            )
            # # Build dynamics feasibility constraints
            # constraints, total_count = (builder
            #     .add_dynamics_feasibility_constraints(
            #         k_cons=k_cons
            #     )
            #     .build()
            # )
            
            # Compute AGHF RHS with augmented Lagrangian
            builder.aghf_wrapper.compute_AGHF_RHS_ALM(
                X, Xd, Xdd, Mu,
                1,  # num_samples = 1
                self.X0_dX0_ddX0, self.Xf_dXf_ddXf, 
                curr_dXi_ds, curr_dMu_ds
            )
            
            # Store results
            mat_dXi_ds[:, ii] = curr_dXi_ds.flatten()
            mat_dMu_ds[:, ii] = curr_dMu_ds.flatten()
        breakpoint()
        print(f"--------xxxxxxxxxx--------End of running tests-----xxxxxxxxxxxxx-------- \n")
        
        expected_rhs_x = self.expected_aghf_rhs_x.T  # Transpose to [4 × 1000]
        expected_rhs_mu = self.expected_dMu_ds.T     # Transpose to [2 × 1000]

        # Test trajectory RHS
        print("\n####### Testing State Dynamics (dX/ds)")
        diff = np.abs(mat_dXi_ds - expected_rhs_x)
        print(f"Max difference in trajectory RHS: {np.max(diff):.2e}")
        
        np.testing.assert_allclose(mat_dXi_ds, expected_rhs_x, rtol=1e-10, atol=1e-12)
        print("✓ Augmented Lagrangian dynamics feasibility RHS for the STATE test passed!")
        
        # Test multiplier RHS
        print("\n####### Testing Multiplier Dynamics (dμ/ds)")
        diff_mu = np.abs(mat_dMu_ds - expected_rhs_mu)
        rel_diff_mu = diff_mu / (np.abs(expected_rhs_mu) + 1e-15)
        
        print(f"Max absolute difference in multiplier rhs: {np.max(diff_mu):.8f}")
        print(f"Max relative difference in multiplier rhs: {np.max(rel_diff_mu):.8f}")

        # Find the worst 10 offenders
        flat_abs_diff = diff_mu.flatten()
        flat_rel_diff = rel_diff_mu.flatten()
        
        # Get indices of worst absolute differences
        worst_abs_indices = np.argsort(-flat_abs_diff)[:10]

        print(f"\n=== TOP 10 WORST ABSOLUTE DIFFERENCES ===")
        for i, worst_idx in enumerate(worst_abs_indices):
            sample_idx = worst_idx // diff_mu.shape[0]  # Which sample (column)
            constraint_idx = worst_idx % diff_mu.shape[0]  # Which constraint (row)
            
            expected_val = expected_rhs_mu[constraint_idx, sample_idx]
            computed_val = mat_dMu_ds[constraint_idx, sample_idx]
            abs_diff = flat_abs_diff[worst_idx]
            rel_diff = flat_rel_diff[worst_idx]
            
            print(f"{i+1:2d}. Sample {sample_idx:3d}, Constraint {constraint_idx}")
            print(f"    Expected: {expected_val:.10f}")
            print(f"    Computed: {computed_val:.10f}")
            print(f"    Abs diff: {abs_diff:.10f}")
            print(f"    Rel diff: {rel_diff:.6f}")
            print()
        
        np.testing.assert_allclose(mat_dMu_ds, expected_rhs_mu, rtol=1e-10, atol=1e-12)
        print("✓ Multiplier dynamics (dμ/ds) for dynamics feasibility test passed!")


if __name__ == "__main__":
    unittest.main()