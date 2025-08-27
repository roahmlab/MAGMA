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

    for(int j=0; j<2*model.nv; j++){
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
        
        // ∂L_aug/∂x (only affects force terms)
        // Same formula as input constraints but much simpler gradients
        double force_upper = (mu_upper * combined_deriv_upper + 
                             2*k_cons * smooth_relu_upper * combined_deriv_upper) * dg_dx_upper;
        
        double force_lower = (mu_lower * combined_deriv_lower + 
                             2*k_cons * smooth_relu_lower * combined_deriv_lower) * dg_dx_lower;

        d_penalty_dx(j) += force_upper + force_lower;


        }
    return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);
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
        
        // DEBUG: Print all values
        // std::cout << "j=" << j << ":" << std::endl;
        // std::cout << "  x(" << j << ")=" << x(j) << std::endl;
        // std::cout << "  lower_limit=" << stateLimitsLower(j) << ", upper_limit=" << stateLimitsUpper(j) << std::endl;
        // std::cout << "  g_lower=" << g_lower << ", g_upper=" << g_upper << std::endl;
        // std::cout << "  S_g_lower=" << S_g_lower << ", S_g_upper=" << S_g_upper << std::endl;
        // std::cout << "  smooth_relu_lower=" << (g_lower * S_g_lower) << std::endl;
        // std::cout << "  smooth_relu_upper=" << (g_upper * S_g_upper) << std::endl;
        // std::cout << "  dmu_ds[" << (2*j) << "]=" << (g_lower * S_g_lower) << std::endl;
        // std::cout << "  dmu_ds[" << (2*j+1) << "]=" << (g_upper * S_g_upper) << std::endl;
        // std::cout << std::endl;
        
        dmu_ds(2*j) = g_lower * S_g_lower;      // smooth_relu(g_lower)
        dmu_ds(2*j+1) = g_upper * S_g_upper;   // smooth_relu(g_upper)
    }
    
    // std::cout << "Final dmu_ds: " << dmu_ds.transpose() << std::endl;
    // std::cout << "=== END DEBUG ===" << std::endl;
    
    return dmu_ds;
}