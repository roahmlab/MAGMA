#include "ActivatedAugmentedLagrangianInputPenalty.h"
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>


ActivatedAugmentedLagrangianInputPenalty::ActivatedAugmentedLagrangianInputPenalty(
    const Model& model_inp, const Data& data_inp,
    const VecX& inputLimitsLower_inp, const VecX& inputLimitsUpper_inp,
    const double c_cons_inp, const double k_cons_inp)
    : ActivatedPenaltyAugLag(model_inp, data_inp) {
    if (inputLimitsLower_inp.size() != model.nv || 
        inputLimitsUpper_inp.size() != model.nv) {
        throw std::invalid_argument("Input limits dimensions mismatch!");
        }
    inputLimitsLower = inputLimitsLower_inp;
    inputLimitsUpper = inputLimitsUpper_inp;
    c_cons = c_cons_inp;
    k_cons = k_cons_inp;
    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);
}


double ActivatedAugmentedLagrangianInputPenalty::compute_value_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& mu
)
{
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);
    VecX u = pino::rnea(model, data, q, v, a);

    double total_penalty = 0.0;

    for (int j = 0; j < model.nv; j++) {

        // Lower bound constraint: g = u_min[j] - u[j]
        double g_lower = inputLimitsLower(j) - u(j);
        double S_g_lower = activation_ins->compute_value(g_lower);
        double smooth_relu_lower = g_lower * S_g_lower;
        double mu_lower = mu(2*j);
        
        // Upper bound constraint: g = u[j] - u_max[j]
        double g_upper = u(j) - inputLimitsUpper(j);
        double S_g_upper = activation_ins->compute_value(g_upper);
        double smooth_relu_upper = g_upper * S_g_upper;
        double mu_upper = mu(2*j+1);
        
        
        
        // ALM terms: μ*smooth_relu(g) + k_cons*smooth_relu(g)²
        total_penalty += mu_upper * smooth_relu_upper + k_cons * smooth_relu_upper * smooth_relu_upper;
        total_penalty += mu_lower * smooth_relu_lower + k_cons * smooth_relu_lower * smooth_relu_lower;
    }
    return total_penalty;
}




std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX> 
ActivatedAugmentedLagrangianInputPenalty::compute_derivatives_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
    const MatX& H, const MatX& H_dot, const VecX& C_dot)
{
    //Checks-
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    if (mu.size() != 2 * model.nv) {
        throw std::invalid_argument("Multiplier dimensions mismatch!");
    }

        //     static int debug_call_count = 0;
        //     bool is_debug_sample = (debug_call_count == 531);
        //     if (is_debug_sample) {
        //         std::cout << "=== DEBUG SAMPLE 531 ===" << std::endl;
            
        //     // Print control inputs
        //     std::cout << "Control inputs u: [" << u(0) << ", " << u(1) << "]" << std::endl;
            
        //     // Print constraint values
        //     std::cout << "g_lower[0]: " << (inputLimitsLower(0) - u(0)) << std::endl;
        //     std::cout << "g_upper[0]: " << (u(0) - inputLimitsUpper(0)) << std::endl;
        //     std::cout << "g_lower[1]: " << (inputLimitsLower(1) - u(1)) << std::endl;
        //     std::cout << "g_upper[1]: " << (u(1) - inputLimitsUpper(1)) << std::endl;
            
        //     // Print activation values for joint 1 (j=1, component 3)
        //     int j = 1;
        //     double g_lower = inputLimitsLower(j) - u(j);
        //     double g_upper = u(j) - inputLimitsUpper(j);
        //     double S_g_lower = activation_ins->compute_value(g_lower);
        //     double S_g_upper = activation_ins->compute_value(g_upper);
            
        //     std::cout << "Joint 1 - g_lower: " << g_lower << ", S(g_lower): " << S_g_lower << std::endl;
        //     std::cout << "Joint 1 - g_upper: " << g_upper << ", S(g_upper): " << S_g_upper << std::endl;
        //     std::cout << "Joint 1 - smooth_relu_lower: " << (g_lower * S_g_lower) << std::endl;
        //     std::cout << "Joint 1 - smooth_relu_upper: " << (g_upper * S_g_upper) << std::endl;
            
        //     // Print multipliers
        //     std::cout << "mu_lower[1]: " << mu(2) << ", mu_upper[1]: " << mu(3) << std::endl;
            
        //     // Print constraint rate
        //     double g_dot_lower = compute_constraint_rate(q, v, a, a_dot, j, -1, H_dot, C_dot);
        //     double g_dot_upper = compute_constraint_rate(q, v, a, a_dot, j, +1, H_dot, C_dot);
        //     std::cout << "g_dot_lower[1]: " << g_dot_lower << std::endl;
        //     std::cout << "g_dot_upper[1]: " << g_dot_upper << std::endl;
            
        //     std::cout << "=== END DEBUG ===" << std::endl;
        // }
        //debug_call_count++;
            //State extraction-
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);
    VecX q_dot = xd.head(model.nv);
    VecX a_dot = xdd.tail(model.nv);
    //std::cout << "[DEBUG] compute_derivatives_with_multipliers called. q.norm() = " << q.norm() << std::endl;
    //Compute all control derivatives at once
    MatX du_dq = MatX::Zero(model.nv, model.nv);
    MatX du_dv = MatX::Zero(model.nv, model.nv);
    MatX du_da = MatX::Zero(model.nv, model.nv);

    pino::computeRNEADerivatives(model, data, q, v, a, du_dq, du_dv, du_da);
    VecX u = data.tau;  // Control inputs

    VecX du_dt = H_dot * a + H * a_dot + C_dot;
    

    // Initialize derivatives
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);
    static std::ofstream g_file;
    // static bool file_opened = false;
    // if (!file_opened) {
    // g_file.open("constraint_values.txt");
    // g_file << "Sample,Joint,g_lower,g_upper,u_value,u_min,u_max\n";
    // file_opened = true;
    // }

    //THE DERIVATIVES HAVE BEEN BLESSED BY THE OMNISSIAH, i hope
    for(int j=0; j<model.nv;j++){
        //upper and lower 
        double g_upper = u(j) - inputLimitsUpper(j);
        double g_lower = inputLimitsLower(j) - u(j);

        // static int sample_count = 0;
        // for(int j=0; j<model.nv; j++){
        //     double g_upper = u(j) - inputLimitsUpper(j);
        //     double g_lower = inputLimitsLower(j) - u(j);
            
        //     g_file << sample_count << "," << j << "," 
        //         << g_lower << "," << g_upper << "," 
        //         << u(j) << "," << inputLimitsLower(j) << "," 
        //         << inputLimitsUpper(j) << "\n";
        // }
        // sample_count++;
        
        // === ACTIVATION FUNCTIONS ===
        double S_g_upper = activation_ins->compute_value(g_upper);
        double dS_dg_upper = activation_ins->compute_derivative(g_upper);
        double d2S_dg2_upper = activation_ins->compute_hessian(g_upper); //non-problematic hessian
        
        double S_g_lower = activation_ins->compute_value(g_lower);
        double dS_dg_lower = activation_ins->compute_derivative(g_lower);
        double d2S_dg2_lower = activation_ins->compute_hessian(g_lower);
        
        // === DERIVED QUANTITIES ===
        double mu_lower = mu(2*j);
        double mu_upper = mu(2*j + 1);
        
        double smooth_relu_upper = g_upper * S_g_upper;
        double smooth_relu_lower = g_lower * S_g_lower;
        
        //[S(g) + g * dS/dg] 
        double combined_deriv_upper = S_g_upper + g_upper * dS_dg_upper;
        double combined_deriv_lower = S_g_lower + g_lower * dS_dg_lower;

        // === CONSTRAINT GRADIENTS ===
        VecX dg_dx_upper = compute_constraint_gradient(j, 1, du_dq, du_dv);   // +pu_j/px
        VecX dg_dx_lower = compute_constraint_gradient(j, -1, du_dq, du_dv);  // -pu_j/px
        
        // === CONSTRAINT RATES ===(should i be calling time derivatives rates? i think so)
        double g_dot_upper = compute_constraint_rate(j, 1, du_dt);   // +du/dt_j
        double g_dot_lower = compute_constraint_rate(j, -1, du_dt);  // -du/dt_j
        
        
        //∂L_aug/∂x*********************************************************
        //∂L_aug/∂x = ∂L_orig/∂x + μ_ctrl * [S(g) + g * dS/dg] * (∓(∂H/∂x · q̈ + ∂C/∂x))
        //            + 2k_cons * smooth_relu(g) * [S(g) + g * dS/dg] * (∓(∂H/∂x · q̈ + ∂C/∂x))
        // or the cleaner version of the thing above-μ*[S(g) + g*dS/dg]*∂g/∂x + 2k*smooth_relu(g)*[S(g) + g*dS/dg]*∂g/∂x
        VecX force_upper = (mu_upper * combined_deriv_upper + 
                           2*k_cons * smooth_relu_upper * combined_deriv_upper) * dg_dx_upper;
        
        VecX force_lower = (mu_lower * combined_deriv_lower + 
                           2*k_cons * smooth_relu_lower * combined_deriv_lower) * dg_dx_lower;

        d_penalty_dx += force_upper + force_lower;
        
        
        
        
        //d/dt[∂L_aug/∂ẋ]******************************************
        //μ*ġ*(2*∂S/∂g + g*∂²S/∂g²)*∂g/∂ẋ + more stuff
        VecX dg_dxd_upper = VecX::Zero(2 * model.nv);
        VecX dg_dxd_lower = VecX::Zero(2 * model.nv);
        dg_dxd_lower.head(model.nv).setZero();
        dg_dxd_upper.head(model.nv).setZero();
        dg_dxd_upper.tail(model.nv) = H.row(j).transpose();     
        dg_dxd_lower.tail(model.nv) = -H.row(j).transpose();

        // Second derivative of activation
        double activation_2nd_deriv_upper = 2 * dS_dg_upper + g_upper * d2S_dg2_upper;
        double activation_2nd_deriv_lower = 2 * dS_dg_lower + g_lower * d2S_dg2_lower;

        VecX momentum_upper = mu_upper * g_dot_upper * activation_2nd_deriv_upper * dg_dxd_upper +
                            
                             2*k_cons * g_dot_upper * combined_deriv_upper * combined_deriv_upper * dg_dxd_upper +
                             2*k_cons * smooth_relu_upper * g_dot_upper * activation_2nd_deriv_upper * dg_dxd_upper;
        
        VecX momentum_lower = mu_lower * g_dot_lower * activation_2nd_deriv_lower * dg_dxd_lower +
                              
                             2*k_cons * g_dot_lower * combined_deriv_lower * combined_deriv_lower * dg_dxd_lower +
                             2*k_cons * smooth_relu_lower * g_dot_lower * activation_2nd_deriv_lower * dg_dxd_lower;

        // Added: μ*∂smooth_relu/∂g*[0; ±Ḣ]
        VecX velocity_coupling_upper = VecX::Zero(2 * model.nv);
        VecX velocity_coupling_lower = VecX::Zero(2 * model.nv);
        velocity_coupling_upper.tail(model.nv) = H_dot.row(j).transpose();
        velocity_coupling_lower.tail(model.nv) = -H_dot.row(j).transpose();
        
        momentum_upper += mu_upper * combined_deriv_upper * velocity_coupling_upper +
                         2*k_cons * smooth_relu_upper * combined_deriv_upper * velocity_coupling_upper;
        
        momentum_lower += mu_lower * combined_deriv_lower * velocity_coupling_lower +
                         2*k_cons * smooth_relu_lower * combined_deriv_lower * velocity_coupling_lower;
        
        d_dt_d_penalty_dxd += momentum_upper + momentum_lower;
    }
    return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);
}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX> 
ActivatedAugmentedLagrangianInputPenalty::get_dL_dx_dL_dxd(
    const VecX& x, const VecX& xd, const VecX& mu,
    const MatX& H)
{
    // Checks
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    if (mu.size() != 2 * model.nv) {
        throw std::invalid_argument("Multiplier dimensions mismatch!");
    }
    if (H.rows() != model.nv || H.cols() != model.nv) {
        throw std::invalid_argument("H has wrong dimensions.");
    }

    // State extraction
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);

    // Compute all control derivatives at once
    MatX du_dq = MatX::Zero(model.nv, model.nv);
    MatX du_dv = MatX::Zero(model.nv, model.nv);
    MatX du_da = MatX::Zero(model.nv, model.nv);

    pino::computeRNEADerivatives(model, data, q, v, a, du_dq, du_dv, du_da);
    VecX u = data.tau;  // Control inputs

    // Initialize derivatives
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);

    for(int j = 0; j < model.nv; j++) {
        // Upper and lower constraints
        double g_upper = u(j) - inputLimitsUpper(j);
        double g_lower = inputLimitsLower(j) - u(j);
        
        // === ACTIVATION FUNCTIONS ===
        double S_g_upper = activation_ins->compute_value(g_upper);
        double dS_dg_upper = activation_ins->compute_derivative(g_upper);
        
        double S_g_lower = activation_ins->compute_value(g_lower);
        double dS_dg_lower = activation_ins->compute_derivative(g_lower);
        
        // === DERIVED QUANTITIES ===
        double mu_lower = mu(2*j);
        double mu_upper = mu(2*j + 1);
        
        double smooth_relu_upper = g_upper * S_g_upper;
        double smooth_relu_lower = g_lower * S_g_lower;
        
        // [S(g) + g * dS/dg]
        double combined_deriv_upper = S_g_upper + g_upper * dS_dg_upper;
        double combined_deriv_lower = S_g_lower + g_lower * dS_dg_lower;

        // === CONSTRAINT GRADIENTS ===
        VecX dg_dx_upper = compute_constraint_gradient(j, 1, du_dq, du_dv);   // +∂u_j/∂x
        VecX dg_dx_lower = compute_constraint_gradient(j, -1, du_dq, du_dv);  // -∂u_j/∂x
        
        // === ∂L_aug/∂x ===
        // ∂L_aug/∂x = μ*[S(g) + g*dS/dg]*∂g/∂x + 2k*smooth_relu(g)*[S(g) + g*dS/dg]*∂g/∂x
        VecX force_upper = (mu_upper * combined_deriv_upper + 
                           2*k_cons * smooth_relu_upper * combined_deriv_upper) * dg_dx_upper;
        
        VecX force_lower = (mu_lower * combined_deriv_lower + 
                           2*k_cons * smooth_relu_lower * combined_deriv_lower) * dg_dx_lower;

        d_penalty_dx += force_upper + force_lower;
        
        // === ∂L_aug/∂ẋ ===
        VecX dg_dxd_upper = VecX::Zero(2 * model.nv);
        VecX dg_dxd_lower = VecX::Zero(2 * model.nv);
        dg_dxd_upper.tail(model.nv) = H.row(j).transpose();     
        dg_dxd_lower.tail(model.nv) = -H.row(j).transpose();

        VecX grad_upper = (mu_upper * combined_deriv_upper + 
                          2*k_cons * smooth_relu_upper * combined_deriv_upper) * dg_dxd_upper;
        
        VecX grad_lower = (mu_lower * combined_deriv_lower + 
                          2*k_cons * smooth_relu_lower * combined_deriv_lower) * dg_dxd_lower;

        d_penalty_dxd += grad_upper + grad_lower;
    }

    return std::make_pair(d_penalty_dx, d_penalty_dxd);
}

ActivatedPenaltyAugLag::VecX 
ActivatedAugmentedLagrangianInputPenalty::compute_multiplier_rhs(
    const VecX& x, const VecX& xd, const VecX& mu)
{
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);
    
    // Compute control inputs
    VecX u = pino::rnea(model, data, q, v, a);
    //VecX u = VecX::Zero(model.nv);
    
    VecX dmu_ds = VecX::Zero(2 * model.nv);

    //Multiplier update:
    for (int j = 0; j < model.nv; j++) {
        // Upper bound constraint
        double g_upper = u(j) - inputLimitsUpper(j);
        double S_g_upper = activation_ins->compute_value(g_upper);
       
        
        // Lower bound constraint
        double g_lower = inputLimitsLower(j) - u(j);
        double S_g_lower = activation_ins->compute_value(g_lower);
        //std::cout << " In input constraints lower, Constraint " << 2*j << ": g=" << g_lower << ", S_g=" << S_g_lower << ", smooth_relu=" << (g_lower * S_g_lower) << std::endl;
        //std::cout << " In input constraints upper, Constraint " << 2*j+1 << ": g=" << g_upper << ", S_g=" << S_g_upper << ", smooth_relu=" << (g_upper * S_g_upper) << std::endl;
        dmu_ds(2*j) = g_lower * S_g_lower;  // smooth_relu(g_lower)
        dmu_ds(2*j+1) = g_upper * S_g_upper;  // smooth_relu(g_upper)
    }
    return dmu_ds;
}

// Helper method to compute constraint gradients
ActivatedPenaltyAugLag::VecX 
ActivatedAugmentedLagrangianInputPenalty::compute_constraint_gradient(
    int joint_idx, int sign, const MatX& du_dq, const MatX& du_dv)
{
    
    
    
    VecX gradient = VecX::Zero(2 * model.nv);
    gradient.head(model.nv) = sign * du_dq.row(joint_idx).transpose();  // ∂u_j/∂q
    gradient.tail(model.nv) = sign * du_dv.row(joint_idx).transpose();  // ∂u_j/∂v
    

    
    return gradient;
}

// Helper method to compute constraint rates
double ActivatedAugmentedLagrangianInputPenalty::compute_constraint_rate(
    int joint_idx, int sign, const VecX& du_dt)
{
    // why is this a function
    
    
    
    return sign * du_dt(joint_idx);
}

