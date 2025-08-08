# unit test for augmented lagrangian input constraints

import numpy as np
import os
from scipy.io import loadmat
import unittest
import ipdb
import aghf_pybind
from ps_aghf.aghf import ALMConstraintBuilder
# Omnissiah's blessings upon this litany
class TestAghfAugmentedLagrangianInputConstraintsRHS(unittest.TestCase):

    def setUp(self):
        base_dir = os.path.join(os.path.dirname(__file__), "..","..")
        base_dir_urdf = os.path.join(os.path.dirname(__file__), "..")
        print(base_dir)
        fp_data_aghf_alm = os.path.join(base_dir, "alm_flow/tests/data_inputconst_changingkandkcons.mat")
        self.data = loadmat(fp_data_aghf_alm)

        self.fp_urdf = os.path.abspath(os.path.join(base_dir_urdf, "urdfs/pendulums/pen-2.urdf"))
        self.N = 2
        self.j_type = (2 * np.ones(shape=(self.N, 1))).astype(dtype=np.double, order='F')

        self.num_tests = int(self.data["num_tests"][0][0])
        
        # Load test data (note: may need to transpose based on your .mat file structure)
        self.test_X = np.transpose(self.data["test_X"]).astype(dtype=np.double, order='F')      # [1000 × 4]
        self.test_Xd = np.transpose(self.data["test_Xd"]).astype(dtype=np.double, order='F')    # [1000 × 4]
        self.test_Xdd = np.transpose(self.data["test_Xdd"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        self.test_Mu = np.transpose(self.data["test_Mu"]).astype(dtype=np.double, order='F')    # [1000 × 4]
        
        self.test_U = np.transpose(self.data["test_U"]).astype(dtype=np.double, order='F')      # [1000 × 2]
        self.test_Umax = np.transpose(self.data["test_Umax"]).astype(dtype=np.double, order='F') # [1000 × 2]
        
        self.test_k = self.data["test_k"]
        self.test_k_cons = self.data["test_k_cons"]
        self.expected_dMu_ds = np.transpose(self.data["test_dMu_ds"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        self.expected_g_vals = np.transpose(self.data["test_g_vals"]).astype(dtype=np.double, order='F')  # [1000 × 4]

        # Expected results
        self.expected_aghf_rhs_x = np.transpose(self.data["AGHF_RHS_res"]).astype(dtype=np.double, order='F')  # [1000 × 4]
        
        # NOTE: You might need expected_aghf_rhs_mu if it's in the .mat file
        # self.expected_aghf_rhs_mu = np.transpose(self.data["AGHF_RHS_mu"]).astype(dtype=np.double, order='F')
        
        # Generate faux D and D2 (placeholders)
        self.D = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')
        self.D2 = np.zeros(shape=(self.num_tests + 2, self.num_tests + 2)).astype(dtype=np.double, order='F')

        # Placeholder endpoint conditions (not used in current implementation)
        self.X0_dX0_ddX0 = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')
        self.Xf_dXf_ddXf = np.zeros(shape=(3, self.N * 2)).astype(dtype=np.double, order='F')

    def test_augmented_lagrangian_input_constraints_rhs(self):
        print("####### Running test_augmented_lagrangian_input_constraints_RHS")
        
        # Output arrays
        mat_dXi_ds = np.zeros(shape=(4,self.num_tests)).astype(dtype=np.double, order='F')      # Trajectory RHS
        mat_dMu_ds = np.zeros(shape=(4,self.num_tests)).astype(dtype=np.double, order='F')      # Multiplier RHS
        u_max = self.test_Umax[0, :].reshape(-1, 1).astype(dtype=np.double, order='F')  # [2×1]
        u_min = (-1) * u_max  # Symmetric bounds
        # Extract parameters
        for i in range(self.num_tests):
            k = self.test_k[:,i]
            k_cons = self.test_k_cons[:,i]
            print("KCONS ***************************",k_cons)
            
            c_cons = 1e3  # You might want to add this to your .mat file

            # Control limits (assuming symmetric bounds for now)
            
            X = self.test_X[i, :].reshape(1, -1).astype(dtype=np.double, order='F')      # [1 × 4]
            Xd = self.test_Xd[i, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 4]
            Xdd = self.test_Xdd[i, :].reshape(1, -1).astype(dtype=np.double, order='F')  # [1 × 4]
            Mu = self.test_Mu[i, :].reshape(1, -1).astype(dtype=np.double, order='F')    # [1 × 2] - multipliers for this sample
            curr_dXi_ds = np.zeros(shape=(1, 4)).astype(dtype=np.double, order='F')
            curr_dMu_ds = np.zeros(shape=(1, 4)).astype(dtype=np.double, order='F')
            # Setup wrapper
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
            constraints, total_count = (builder
                .add_input_constraints(
                    u_lower=u_min, 
                    u_upper=u_max, 
                    c_cons=c_cons, 
                    k_cons=k_cons
                )
                .build()
            )
            
            
            builder.aghf_wrapper.compute_AGHF_RHS_ALM(
                X, Xd, Xdd, Mu,
                1,  # num_samples = 1
                self.X0_dX0_ddX0, self.Xf_dXf_ddXf, 
                curr_dXi_ds, curr_dMu_ds
            )
            #ipdb.set_trace()
            mat_dXi_ds[:, i] = curr_dXi_ds.flatten()
            mat_dMu_ds[:, i] = curr_dMu_ds.flatten()

        diff = np.abs(mat_dXi_ds - self.expected_aghf_rhs_x.T)
        rtol = 1e-10
        atol = 1e-12
        tolerance_mask = diff > (atol + rtol * np.abs(self.expected_aghf_rhs_x.T))
        failing_indices = np.where(tolerance_mask)
        failing_samples = failing_indices[0]
        failing_components = failing_indices[1]
        print(f"\nFirst 10 failing cases:")
        for i in range(min(10, len(failing_samples))):
            sample_idx = failing_samples[i]
            comp_idx = failing_components[i]
            expected_val = self.expected_aghf_rhs_x[sample_idx, comp_idx]
            computed_val = mat_dXi_ds[sample_idx, comp_idx]
            abs_diff = diff[sample_idx, comp_idx]
            rel_diff = abs_diff / (np.abs(expected_val) + 1e-15)
            
            print(f"  {i+1}. Sample {sample_idx}, Component {comp_idx}")
            print(f"     Expected: {expected_val:.8e}")
            print(f"     Computed: {computed_val:.8e}")
            # print(f"     Abs diff: {abs_diff:.8e}")
            # print(f"     Rel diff: {rel_diff:.8e}")    
        print(f"\n=== COMPUTED VS EXPECTED COMPARISON (Worst 5) ===")
        diff_failing = diff[tolerance_mask]

        worst_indices = np.argsort(-diff_failing)[:5]
        for i, worst_idx in enumerate(worst_indices):
            original_idx = np.where(tolerance_mask.flatten())[0][worst_idx]
            sample_idx = original_idx // 4
            comp_idx = original_idx % 4
            
            print(f"\n--- Worst Case {i+1}: Sample {sample_idx}, Component {comp_idx} ---")
            
            # Show the specific failing element
            expected_val = self.expected_aghf_rhs_x[sample_idx, comp_idx]
            computed_val = mat_dXi_ds[sample_idx, comp_idx]
            abs_diff = np.abs(computed_val - expected_val)
            rel_diff = abs_diff / (np.abs(expected_val) + 1e-15)
            
            print(f"  Failing element:")
            print(f"    Expected: {expected_val:.12e}")
            print(f"    Computed: {computed_val:.12e}")
            print(f"    Abs diff: {abs_diff:.12e}")
            print(f"    Rel diff: {rel_diff:.12e}")

        
        # max_diff_idx = np.unravel_index(np.argmax(diff), diff.shape)
        # failing_sample = max_diff_idx[0]
        # failing_component = max_diff_idx[1]

        # print(f"Failing sample: {failing_sample}, component: {failing_component}")
        # print(f"Input X: {self.test_X[failing_sample, :]}")
        # print(f"Input Xd: {self.test_Xd[failing_sample, :]}")
        # print(f"Input Mu: {self.test_Mu[failing_sample, :]}")
        # print(f"Expected: {self.expected_aghf_rhs_x[failing_sample, failing_component]}")
        # print(f"Computed: {mat_dXi_ds[failing_sample, failing_component]}")
        
        # Compare trajectory RHS
        # print(f"Expected trajectory RHS shape: {self.expected_aghf_rhs_x.shape}")
        # print(f"Computed trajectory RHS shape: {mat_dXi_ds.shape}")
        # print(f"Max difference in trajectory RHS: {np.max(np.abs(mat_dXi_ds - self.expected_aghf_rhs_x))}")
        # # In your unit test, add these debug prints before the assertion:
        # print(f"Expected shape: {self.expected_aghf_rhs_x.shape}")
        # print(f"Computed shape: {mat_dXi_ds.shape}")
        # print(f"Max expected value: {np.max(np.abs(self.expected_aghf_rhs_x))}")
        # print(f"Max computed value: {np.max(np.abs(mat_dXi_ds))}")
        # print(f"Max absolute difference: {np.max(np.abs(mat_dXi_ds - self.expected_aghf_rhs_x))}")
        # print(f"Max relative difference: {np.max(np.abs((mat_dXi_ds - self.expected_aghf_rhs_x) / (self.expected_aghf_rhs_x + 1e-15)))}")

        # # Check if we're getting mostly zeros
        # print(f"Number of near-zero computed values: {np.sum(np.abs(mat_dXi_ds) < 1e-10)}")
        # print(f"Number of near-zero expected values: {np.sum(np.abs(self.expected_aghf_rhs_x) < 1e-10)}")
        np.testing.assert_allclose(mat_dXi_ds, self.expected_aghf_rhs_x.T, 
                                   rtol=1e-10, atol=1e-12)
        
        # TODO: Add multiplier RHS comparison when you have expected values
        # np.testing.assert_allclose(mat_dMu_ds, self.expected_aghf_rhs_mu, 
        #                           rtol=1e-10, atol=1e-12)
        
        print(" Augmented Lagrangian input constraints RHS for the STATE test passed!")
        # NEW: Test multiplier RHS
        print("\n####### Testing Multiplier Dynamics (dμ/ds)")
        
        diff_mu = np.abs(mat_dMu_ds - self.expected_dMu_ds.T)
        max_diff_mu = np.max(diff_mu)
        print(f"Max difference in multiplier RHS: {max_diff_mu:.2e}")
        rtol_mu = 1e-10
        atol_mu = 1e-12
        np.testing.assert_allclose(mat_dMu_ds, self.expected_dMu_ds.T, 
                               rtol=rtol_mu, atol=atol_mu)
        print("✓ Multiplier dynamics (dμ/ds) test passed!")

if __name__ == "__main__":
    unittest.main()