#include "ActivatedAugmentedLagrangianStateConstraints.h"


ActivatedAugmentedLagrangianStateConstraints::ActivatedAugmentedLagrangianStateConstraints(
    const Model& model_inp, const Data& data_inp,
    const VecX& stateLimitsLower_inp, const VecX& stateLimitsUpper_inp,
    const double c_cons_inp, const double k_cons_inp)
    : ActivatedPenaltyAugLag(model_inp, data_inp){
    
    
    if (stateLimitsLower_inp.size() != 2 * model.nv || 
        stateLimitsUpper_inp.size() != 2 * model.nv) {
        throw std::invalid_argument("State limits dimensions mismatch!");
    }
    stateLimitsLower = stateLimitsLower_inp;
    stateLimitsUpper = stateLimitsUpper_inp;
    c_cons = c_cons_inp;
    k_cons = k_cons_inp;

    k_cons_upper = VecX::Constant(2 * model.nv, k_cons);
    k_cons_lower = VecX::Constant(2 * model.nv, k_cons);
    prev_g_values_upper = VecX::Zero(2 * model.nv);
    prev_g_values_lower = VecX::Zero(2 * model.nv);
    
    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);
    lower_cons = std::make_unique<LowerDifferenceInequalityConstraint>();
    upper_cons = std::make_unique<UpperDifferenceInequalityConstraint>();


    }



double ActivatedAugmentedLagrangianStateConstraints::compute_value_with_multipliers(const VecX& x, const VecX& xd, const VecX& mu){
    double total_penalty = 0.0;
    for (int j = 0; j < 2 * model.nv; j++){
        // Lower bound constraint: g = x_min[j] - x[j]
        double g_lower = lower_cons->compute_value(x(j), stateLimitsLower(j));
        double S_g_lower = activation_ins->compute_value(g_lower);
        double smooth_relu_lower = g_lower * S_g_lower;
        double mu_lower = mu(2*j);
        //std::cout << "compute_value_with_multipliers for state constraints" << std::endl;
        // Upper bound constraint: g = x[j] - x_max[j]
        double g_upper = upper_cons->compute_value(x(j), stateLimitsUpper(j));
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
ActivatedAugmentedLagrangianStateConstraints::compute_derivatives_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
    const MatX& H, const MatX& H_dot, const VecX& C_dot){


    
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    if (mu.size() != 4 * model.nv) {
        throw std::invalid_argument("Multiplier dimensions mismatch!");
    }

    // Initialize derivatives
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);  // This stays zero for state constraints
    bool should_check_adaptation = (++rhs_call_count % check_interval == 0);
    bool has_violation = false;
    for(int j=0; j<2*model.nv; j++){
        // Upper and lower constraints
        double g_upper = upper_cons->compute_value(x(j), stateLimitsUpper(j));
        double g_lower = lower_cons->compute_value(x(j), stateLimitsLower(j));
        // if (should_check_adaptation) {
        //     // Check upper constraint adaptation
        //     double prev_g_upper = (j < prev_g_values_upper.size()) ? prev_g_values_upper(j) : g_upper;
        //     if (g_upper > 1e-4 && g_upper > 0.9 * prev_g_upper) {
        //         k_cons_upper(j) *= 1.2;
        //     }
        //     prev_g_values_upper(j) = g_upper;
            
        //     // Check lower constraint adaptation  
        //     double prev_g_lower = (j < prev_g_values_lower.size()) ? prev_g_values_lower(j) : g_lower;
        //     if (g_lower > 1e-4 && g_lower > 0.9 * prev_g_lower){
        //         k_cons_lower(j) *= 1.2;
        //     }
        //     prev_g_values_lower(j) = g_lower;
        // }
        // if (should_check_adaptation) {
        //     // tuning knobs (class members or constants)
        //     const double adapt_tol = 1e-4;        // ignore tiny violations
        //     const double adapt_gain = 0.2;        // fractional proportional gain (20%)
        //             // absolute cap
        //     const double k_cons_min = 1e-6;       // floor to avoid zero
        //     const double decay_factor = 0.995;    // small decay when improving

        //     // Upper
        //     double prev_g_upper = (j < prev_g_values_upper.size()) ? prev_g_values_upper(j) : g_upper;
        //     if (g_upper > adapt_tol && g_upper > 0.9 * prev_g_upper) {
        //         // proportional multiplicative update (gentler than fixed *1.2)
        //         double frac = std::min(adapt_gain * (g_upper / (prev_g_upper + 1e-12)), 0.5);
        //         k_cons_upper(j) = std::min(k_cons_upper(j) * (1.0 + frac), k_cons_max);
        //     } else if (g_upper < 0.5 * prev_g_upper) {
        //         // gentle decay back towards initial
        //         k_cons_upper(j) = std::max(k_cons_upper(j) * decay_factor, k_cons_min);
        //     }
        //     prev_g_values_upper(j) = g_upper;

        //     // Lower (fixed typo: use prev_g_lower)
        //     double prev_g_lower = (j < prev_g_values_lower.size()) ? prev_g_values_lower(j) : g_lower;
        //     if (g_lower > adapt_tol && g_lower > 0.9 * prev_g_lower) {
        //         double frac = std::min(adapt_gain * (g_lower / (prev_g_lower + 1e-12)), 0.5);
        //         k_cons_lower(j) = std::min(k_cons_lower(j) * (1.0 + frac), k_cons_max);
        //     } else if (g_lower < 0.5 * prev_g_lower) {
        //         k_cons_lower(j) = std::max(k_cons_lower(j) * decay_factor, k_cons_min);
        //     }
        //     prev_g_values_lower(j) = g_lower;
        // }

        // Activation functions
        double S_g_upper = activation_ins->compute_value(g_upper);
        double dS_dg_upper = activation_ins->compute_derivative(g_upper);
        
        double S_g_lower = activation_ins->compute_value(g_lower);
        double dS_dg_lower = activation_ins->compute_derivative(g_lower);
        
        // Derived quantities
        double mu_lower = mu(2*j);
        double mu_upper = mu(2*j + 1);
        
        double smooth_relu_upper = g_upper * S_g_upper;
        double smooth_relu_lower = g_lower * S_g_lower;
        
        // [S(g) + g * dS/dg]
        double combined_deriv_upper = S_g_upper + g_upper * dS_dg_upper;
        double combined_deriv_lower = S_g_lower + g_lower * dS_dg_lower;

        // Constraint gradients
        double dg_dx_upper = upper_cons->compute_derivative(x(j), stateLimitsUpper(j));  // +1
        double dg_dx_lower = lower_cons->compute_derivative(x(j), stateLimitsLower(j));  // -1
        
        // ∂L_aug/∂x (only affects force terms)
        // Same formula as input constraints but much simpler gradients
        double force_upper = (mu_upper * combined_deriv_upper + 
                             2*k_cons * smooth_relu_upper * combined_deriv_upper) * dg_dx_upper;
        
        double force_lower = (mu_lower * combined_deriv_lower + 
                             2*k_cons* smooth_relu_lower * combined_deriv_lower) * dg_dx_lower;

        d_penalty_dx(j) += force_upper + force_lower;


        }
    return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);
}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX> 
ActivatedAugmentedLagrangianStateConstraints::get_dL_dx_dL_dxd(
    const VecX& x, const VecX& xd, const VecX& mu,
    const MatX& H)
{
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    if (mu.size() != 4 * model.nv) {
        throw std::invalid_argument("Multiplier dimensions mismatch!");
    }

    // Initialize derivatives
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);  // Stays zero - no velocity dependence

    for(int j = 0; j < 2 * model.nv; j++) {
        // Upper and lower constraints
        double g_upper = upper_cons->compute_value(x(j), stateLimitsUpper(j));
        double g_lower = lower_cons->compute_value(x(j), stateLimitsLower(j));

        // Activation functions
        double S_g_upper = activation_ins->compute_value(g_upper);
        double dS_dg_upper = activation_ins->compute_derivative(g_upper);
        
        double S_g_lower = activation_ins->compute_value(g_lower);
        double dS_dg_lower = activation_ins->compute_derivative(g_lower);
        
        // Derived quantities
        double mu_lower = mu(2*j);
        double mu_upper = mu(2*j + 1);
        
        double smooth_relu_upper = g_upper * S_g_upper;
        double smooth_relu_lower = g_lower * S_g_lower;
        
        // [S(g) + g * dS/dg]
        double combined_deriv_upper = S_g_upper + g_upper * dS_dg_upper;
        double combined_deriv_lower = S_g_lower + g_lower * dS_dg_lower;

        // Constraint gradients
        double dg_dx_upper = upper_cons->compute_derivative(x(j), stateLimitsUpper(j));  // +1
        double dg_dx_lower = lower_cons->compute_derivative(x(j), stateLimitsLower(j));  // -1
        
        // ∂L_aug/∂x
        double force_upper = (mu_upper * combined_deriv_upper + 
                             2*k_cons * smooth_relu_upper * combined_deriv_upper) * dg_dx_upper;
        
        double force_lower = (mu_lower * combined_deriv_lower + 
                             2*k_cons * smooth_relu_lower * combined_deriv_lower) * dg_dx_lower;

        d_penalty_dx(j) += force_upper + force_lower;
    }
    
    return std::make_pair(d_penalty_dx, d_penalty_dxd);
}

// ActivatedPenaltyAugLag::VecX 
// ActivatedAugmentedLagrangianStateConstraints::compute_multiplier_rhs(
//     const VecX& x, const VecX& xd, const VecX& mu) {
    
//     VecX dmu_ds = VecX::Zero(4 * model.nv);

//     for (int j = 0; j < 2 * model.nv; j++) {
//         // Upper bound constraint
//         double g_upper = upper_cons->compute_value(x(j), stateLimitsUpper(j));
//         double S_g_upper = activation_ins->compute_value(g_upper);
        
//         // Lower bound constraint
//         double g_lower = lower_cons->compute_value(x(j), stateLimitsLower(j));
//         double S_g_lower = activation_ins->compute_value(g_lower);
        
//         dmu_ds(2*j) = g_lower * S_g_lower;      // smooth_relu(g_lower)
//         dmu_ds(2*j+1) = g_upper * S_g_upper;   // smooth_relu(g_upper)
//     }
    
//     return dmu_ds;
// }

ActivatedPenaltyAugLag::VecX 
ActivatedAugmentedLagrangianStateConstraints::compute_multiplier_rhs(
    const VecX& x, const VecX& xd, const VecX& mu) {
    
    VecX dmu_ds = VecX::Zero(4 * model.nv);

    // DEBUG: Print inputs for failing sample
    // std::cout << "=== DEBUG MULTIPLIER RHS ===" << std::endl;
    // std::cout << "x: " << x.transpose() << std::endl;
    // std::cout << "stateLimitsLower: " << stateLimitsLower.transpose() << std::endl;
    // std::cout << "stateLimitsUpper: " << stateLimitsUpper.transpose() << std::endl;

    for (int j = 0; j < 2 * model.nv; j++) {
        // Upper bound constraint
        double g_upper = upper_cons->compute_value(x(j), stateLimitsUpper(j));
        double S_g_upper = activation_ins->compute_value(g_upper);
        
        // Lower bound constraint
        double g_lower = lower_cons->compute_value(x(j), stateLimitsLower(j));
        double S_g_lower = activation_ins->compute_value(g_lower);
        
        
        
        
        //std::cout << " In state constraints lower, Constraint " << 2*j << ": g=" << g_lower << ", S_g=" << S_g_lower << ", smooth_relu=" << (g_lower * S_g_lower) << std::endl;
        //std::cout << " In state constraints upper, Constraint " << 2*j+1 << ": g=" << g_upper << ", S_g=" << S_g_upper << ", smooth_relu=" << (g_upper * S_g_upper) << std::endl;
        
        dmu_ds(2*j) = g_lower * S_g_lower;      // smooth_relu(g_lower)
        dmu_ds(2*j+1) = g_upper * S_g_upper;   // smooth_relu(g_upper)
    }
    
    // std::cout << "Final dmu_ds: " << dmu_ds.transpose() << std::endl;
    // std::cout << "=== END DEBUG ===" << std::endl;
    
    return dmu_ds;
}