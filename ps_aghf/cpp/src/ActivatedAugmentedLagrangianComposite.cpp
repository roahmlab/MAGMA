#include "ActivatedAugmentedLagrangianComposite.h"

ActivatedAugmentedLagrangianComposite::ActivatedAugmentedLagrangianComposite(
    const Model& model_inp, const Data& data_inp)
    : ActivatedPenaltyAugLag(model_inp, data_inp) {
    
    std::cout << "Created composite ALM penalty object" << std::endl;
}

void ActivatedAugmentedLagrangianComposite::add_input_constraints(
    const VecX& u_lower, const VecX& u_upper, double c_cons, double k_cons) {
    
    auto input_penalty = std::make_unique<ActivatedAugmentedLagrangianInputPenalty>(
        model, data, u_lower, u_upper, c_cons, k_cons);
    
    int constraint_count = 2 * model.nv;  // Upper + lower for each joint
    
    ConstraintInfo info;
    info.penalty_object = std::move(input_penalty);
    info.start_index = total_constraints;
    info.constraint_count = constraint_count;
    info.type = "input";
    
    constraints.push_back(std::move(info));
    total_constraints += constraint_count;
    
    std::cout << "Added input constraints: " << constraint_count << " constraints, "
              << "total now: " << total_constraints << std::endl;
}

void ActivatedAugmentedLagrangianComposite::add_state_constraints(
    const VecX& x_lower, const VecX& x_upper, double c_cons, double k_cons) {
    
    auto state_penalty = std::make_unique<ActivatedAugmentedLagrangianStateConstraints>(
        model, data, x_lower, x_upper, c_cons, k_cons);
    
    int constraint_count = 4 * model.nv;  // Upper + lower for each state (4 states for double pendulum)
    
    ConstraintInfo info;
    info.penalty_object = std::move(state_penalty);
    info.start_index = total_constraints;
    info.constraint_count = constraint_count;
    info.type = "state";
    
    constraints.push_back(std::move(info));
    total_constraints += constraint_count;
    
    std::cout << "Added state constraints: " << constraint_count << " constraints, "
              << "total now: " << total_constraints << std::endl;
}

void ActivatedAugmentedLagrangianComposite::add_obstacle_constraints(
    const MatX& obstacles_info, double c_cons, double k_cons) {
    
    auto obstacle_penalty = std::make_unique<ActivatedAugmentedLagrangianSphereAvoidancePenalty>(
        model, data, k_cons, c_cons, obstacles_info);
    
    int num_obstacles = obstacles_info.rows();
    int num_active_frames = model.joints.size() - 1;  // Same logic as sphere avoidance
    int constraint_count = num_active_frames * num_obstacles;
    
    ConstraintInfo info;
    info.penalty_object = std::move(obstacle_penalty);
    info.start_index = total_constraints;
    info.constraint_count = constraint_count;
    info.type = "obstacles";
    
    constraints.push_back(std::move(info));
    total_constraints += constraint_count;
    
    std::cout << "Added obstacle constraints: " << constraint_count << " constraints, "
              << "total now: " << total_constraints << std::endl;
}

void ActivatedAugmentedLagrangianComposite::add_box_constraints(
const std::vector<Vec3>& box_centers,
    const std::vector<Vec3>& box_orientations, 
    const std::vector<Vec3>& box_sizes,
    const std::vector<double>& joint_radii,
    double c_cons, double k_cons  
){
    auto box_penalty = std::make_unique<ActivatedAugmentedLagrangianBoxPenalty>(
        model, data, box_centers, box_orientations, box_sizes, joint_radii, c_cons, k_cons);
    
    int num_obstacles = box_centers.size();
    int num_active_frames = model.joints.size() - 1; // Same as sphere logic
    int constraint_count = num_active_frames * num_obstacles;
    
    ConstraintInfo info;
    info.penalty_object = std::move(box_penalty);
    info.start_index = total_constraints;
    info.constraint_count = constraint_count;
    info.type = "boxes";
    
    constraints.push_back(std::move(info));
    total_constraints += constraint_count;
    
    std::cout << "Added box constraints: " << constraint_count << " constraints, "
              << "total now: " << total_constraints << std::endl;

}

void ActivatedAugmentedLagrangianComposite::add_dynamic_feasibility_constraints(
    double k_cons, double scaling) {
    
    auto dyn_feas_penalty = std::make_unique<ActivatedAugmentedLagrangianDynamicFeasibility>(
        model, data, k_cons, scaling);
    
    int constraint_count = model.nv;  // N - M, this WILL break if model.nv != M
    ConstraintInfo info;
    info.penalty_object = std::move(dyn_feas_penalty);
    info.start_index = total_constraints;
    info.constraint_count = constraint_count;
    info.type = "dynamic_feasibility";
    
    constraints.push_back(std::move(info));
    total_constraints += constraint_count;
    
    std::cout << "Added dynamic feasibility constraints: " << constraint_count 
              << " constraints, total now: " << total_constraints << std::endl;
}
void ActivatedAugmentedLagrangianComposite::set_dynamics_data_for_feasibility(
    const MatX& dFD_dq, const MatX& dFD_dv, const VecX& FD_0) {
    //propagate dynamics to dynamic feasibility constraint class
    for (auto& constraint : constraints) {
        if (constraint.type == "dynamic_feasibility") {
            auto* dyn_feas = static_cast<ActivatedAugmentedLagrangianDynamicFeasibility*>(
                constraint.penalty_object.get());
            dyn_feas->set_dynamics_data(dFD_dq, dFD_dv, FD_0);
        }
    }
}

// void ActivatedAugmentedLagrangianComposite::set_xdd_for_feasibility(const VecX& xdd) {
//     // Propagate xdd to dynamic feasibility constraint class for r2 constraint
//     for (auto& constraint : constraints) {
//         if (constraint.type == "dynamic_feasibility") {
//             auto* dyn_feas = static_cast<ActivatedAugmentedLagrangianDynamicFeasibility*>(
//                 constraint.penalty_object.get());
//             dyn_feas->set_xdd_cached(xdd);
//         }
//     }
// }

double ActivatedAugmentedLagrangianComposite::compute_value_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& mu) {
    
    double total_value = 0.0;
    
    for (const auto& constraint : constraints) {
        // Extract the relevant multipliers for this constraint type
        // if (constraint.type == "dynamic_feasibility"){
        //     continue;
        // }
        VecX mu_subset = mu.segment(constraint.start_index, constraint.constraint_count);
        
        // Compute the value for this constraint type
        double constraint_value = constraint.penalty_object->compute_value_with_multipliers(x, xd, mu_subset);
        total_value += constraint_value;
    }
    
    return total_value;
}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX> 
ActivatedAugmentedLagrangianComposite::compute_derivatives_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
    const MatX& H, const MatX& H_dot, const VecX& C_dot) {
    
    // Initialize combined derivatives
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);
    
    for (const auto& constraint : constraints) {
        // Extract the relevant multipliers for this constraint type
        VecX mu_subset = mu.segment(constraint.start_index, constraint.constraint_count);
        
        // Compute derivatives for this constraint type
        auto derivatives = constraint.penalty_object->compute_derivatives_with_multipliers(
            x, xd, xdd, mu_subset, H, H_dot, C_dot);
        
        // Add to combined derivatives
        d_penalty_dx += derivatives.first;
        d_dt_d_penalty_dxd += derivatives.second;
    }
    
    return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);
}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX> 
ActivatedAugmentedLagrangianComposite::get_dL_dx_dL_dxd(
    const VecX& x, const VecX& xd, const VecX& mu,
    const MatX& H){
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv); //maybe a bit confusing to have time derivative here?

    for (const auto& constraint : constraints) {
        // Extract the relevant multipliers for this constraint type
        VecX mu_subset = mu.segment(constraint.start_index, constraint.constraint_count);
       
        // Compute derivatives for this constraint type
        auto derivatives = constraint.penalty_object->get_dL_dx_dL_dxd(x, xd, mu_subset, H);
        
        // Add to combined derivatives
        d_penalty_dx += derivatives.first;
        d_dt_d_penalty_dxd += derivatives.second;
    }
    
    return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);

    }

ActivatedPenaltyAugLag::VecX
 ActivatedAugmentedLagrangianComposite::compute_multiplier_rhs(
    const VecX& x, const VecX& xd, const VecX& mu) {
    
    VecX dmu_ds = VecX::Zero(total_constraints);
    
    for (const auto& constraint : constraints) {
        // Extract the relevant multipliers for this constraint type
        VecX mu_subset = mu.segment(constraint.start_index, constraint.constraint_count);
        
        // Compute multiplier RHS for this constraint type
        VecX constraint_dmu_ds = constraint.penalty_object->compute_multiplier_rhs(x, xd, mu_subset);
        
        // Place in the correct position of the combined vector
        dmu_ds.segment(constraint.start_index, constraint.constraint_count) = constraint_dmu_ds;
    }
    
    return dmu_ds;
}

void ActivatedAugmentedLagrangianComposite::clear_constraints() {
    constraints.clear();
    total_constraints = 0;
    std::cout << "Cleared all constraints" << std::endl;
}