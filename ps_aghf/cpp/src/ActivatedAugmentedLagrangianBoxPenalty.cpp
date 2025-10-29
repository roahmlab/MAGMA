#include "ActivatedAugmentedLagrangianBoxPenalty.h"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"

ActivatedAugmentedLagrangianBoxPenalty::ActivatedAugmentedLagrangianBoxPenalty(
   const Model& model_inp, const Data& data_inp,
   const std::vector<Vec3>& box_centers,
   const std::vector<Vec3>& box_orientations,
   const std::vector<Vec3>& box_sizes,
   const std::vector<double>& joint_radii,
   double c_cons, double k_cons
): ActivatedPenaltyAugLag(model_inp, data_inp){
this->k_cons = k_cons;
this->c_cons = c_cons;
num_obstacles = box_centers.size();
// first_iteration(true)
// Store box parameters
boxCenters = box_centers;
boxOrientations = box_orientations;
boxSizes = box_sizes;
jointRadii = joint_radii;

// Create rotation matrices
boxR.resize(num_obstacles);
for (int i = 0; i < num_obstacles; i++) {
    const Vec3& rpy = box_orientations[i];
    Mat3 R = (Eigen::AngleAxisd(rpy[2], Vec3::UnitZ()) *
                Eigen::AngleAxisd(rpy[1], Vec3::UnitY()) *
                Eigen::AngleAxisd(rpy[0], Vec3::UnitX())).matrix();
    boxR[i] = R;
}
activation_ins = std::make_unique<TanhActivation>(c_cons);
box_ineq_cons = std::make_unique<BoxInequalityConstraint>(model_inp);

num_active_frames = model.joints.size() - 1;  // Same as sphere logic
total_constraints = num_active_frames * num_obstacles;
//k_per_constraint = VecX::Constant(total_constraints, k_cons);
//g_previous = VecX::Zero(total_constraints);
// std::cout << "Box penalty: " << num_obstacles << " obstacles, "
//               << num_active_frames << " frames, "
//               << total_constraints << " total constraints" << std::endl;

}

double ActivatedAugmentedLagrangianBoxPenalty::compute_value_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& mu
){
    const VecX& q = x.head(model.nv);
    //Update positions
    pino::forwardKinematics(model, data, q);
    pino::updateFramePlacements(model, data);

    double total_penalty = 0;
    int constraint_idx = 0;

    for (int i = 1; i < model.joints.size(); i++){
        auto frameId = i;
        const Vec3 frame_position = data.oMi[frameId].translation();

        for (int j = 0; j < num_obstacles; j++) {
            // Constraint: g = r - d(p, box)
            double g = box_ineq_cons->compute_value(frame_position,
                                                   boxCenters[j],
                                                   boxR[j],
                                                   boxSizes[j],
                                                   jointRadii[i]);
            double S_g = activation_ins->compute_value(g);
            double smooth_relu = g * S_g;
            double mu_val = mu(constraint_idx);
            
            // ALM terms: mu*smooth_relu(g) + k_cons*smooth_relu(g)^2
            total_penalty += mu_val * smooth_relu + k_cons * smooth_relu * smooth_relu;
            constraint_idx++;    
        }
    }
return total_penalty;
}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX>
ActivatedAugmentedLagrangianBoxPenalty::compute_derivatives_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
    const MatX& H, const MatX& H_dot, const VecX& C_dot
){
    const VecX& q = x.head(model.nv); 
    //const VecX& v = x.tail(model.nv); //qdot-do we need this thing
    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);
    Data::Matrix6x J(6, model.nv);
    MatX dFK_dx = MatX::Zero(3, 2 * model.nv);
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    //VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);
    VecX current_g_values = VecX::Zero(total_constraints);
    VecX dg_dx = VecX::Zero(x.size());
    
    int constraint_idx = 0;

    for (int i = 1; i < model.joints.size(); i++) {
        auto frameId = i;
        const Vec3 frame_position = data.oMi[frameId].translation();

        J.setZero();
        pino::getJointJacobian(model, data, frameId, pino::LOCAL_WORLD_ALIGNED, J);
        dFK_dx.leftCols(model.nv) = J.topRows(3); // Right columns remain zero

        for (int j = 0; j < num_obstacles; j++) {
            // Constraint value
            double g = box_ineq_cons->compute_value(frame_position,
                                                   boxCenters[j],
                                                   boxR[j],
                                                   boxSizes[j],
                                                   jointRadii[i]);
            
            //current_g_values(constraint_idx) = g;
            //double k_current = k_per_constraint(constraint_idx);
            // Activation functions
            double S_g = activation_ins->compute_value(g);
            double dS_dg = activation_ins->compute_derivative(g);
            //double d2S_dg2 = activation_ins->compute_hessian(g);
            
            // Derived quantities
            double mu_val = mu(constraint_idx);
            double smooth_relu = g * S_g;
            double combined_deriv = S_g + g * dS_dg;  // [S(g) + g * dS/dg]
            double dsmooth_relu_dg = S_g + g * dS_dg;

            // Constraint gradient ∂g/∂x
            dg_dx = box_ineq_cons->compute_derivative(frame_position,
                                                          boxCenters[j],
                                                          boxR[j],
                                                          boxSizes[j],
                                                          dFK_dx);

            // ∂g/∂ẋ = 0 for box constraints (geometric, position-only)
            
            VecX dS_dx = (S_g + g*dS_dg)*dg_dx;
            VecX dmax_dx = (g*dS_dx) + (S_g*dg_dx);
            
            VecX force =  mu_val*dmax_dx + 2*k_cons*dmax_dx;

            
            
            // ∂L_aug/∂x = μ*[S(g) + g*dS/dg]*∂g/∂x + 2k*smooth_relu(g)*[S(g) + g*dS/dg]*∂g/∂x
            // VecX force = (mu_val * combined_deriv + 
            //              2*k_cons * smooth_relu * combined_deriv) * dg_dx;
            d_penalty_dx += force;
            
            

            constraint_idx++;
        }

    }
     return std::make_pair(d_penalty_dx,VecX::Zero(2 * model.nv));
}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX> ActivatedAugmentedLagrangianBoxPenalty::get_dL_dx_dL_dxd(
    const VecX& x, 
    const VecX& xd, 
    const VecX& mu,
    const MatX& H) {
    
    // Option 1: Delegate to your existing function with default/zero values
    VecX xdd = VecX::Zero(x.size());
    MatX H_dot = MatX::Zero(H.rows(), H.cols());
    VecX C_dot = VecX::Zero(x.size());
    
    return compute_derivatives_with_multipliers(x, xd, xdd, mu, H, H_dot, C_dot);
    
    // Option 2: Or implement directly if the logic is different
    // VecX dL_dx = /* your computation */;
    // VecX dL_dxd = /* your computation */;
    // return std::make_pair(dL_dx, dL_dxd);
}

ActivatedPenaltyAugLag::VecX
ActivatedAugmentedLagrangianBoxPenalty::compute_multiplier_rhs(
    const VecX& x, const VecX& xd, const VecX& mu) {
    const VecX& q = x.head(model.nv);

    pino::forwardKinematics(model, data, q);
    pino::updateFramePlacements(model, data);
        //OMNISSIAH's blessings upon this wretched code
    VecX dmu_ds = VecX::Zero(total_constraints);
    int constraint_idx = 0;

    for (int i = 1; i < model.joints.size(); i++) {
        auto frameId = i;
        const Vec3 frame_position = data.oMi[frameId].translation();

        for (int j = 0; j < num_obstacles; j++) {
            double g = box_ineq_cons->compute_value(frame_position,
                                                   boxCenters[j],
                                                   boxR[j],
                                                   boxSizes[j],
                                                   jointRadii[i]);
            


            //double act_g = mu(constraint_idx) + 1e2*g ; 
            double S_g = activation_ins->compute_value(g);
            // double p = 1e2 + 1e5*g;
            
            //double g_S_g = g * S_g;
            // if (g > 1e-6 && g < 1) {
            //     dmu_ds(constraint_idx) = (g * S_g) + 1.00;
            // } else {
            //     dmu_ds(constraint_idx) = (g * S_g);  // smooth_relu(g)
            // }

            dmu_ds(constraint_idx) =1e2*g * S_g;  // smooth_relu(g)
            //dmu_ds(constraint_idx) = (act_g* S_g) - mu(constraint_idx);  // smooth_relu(g)
            constraint_idx++;
        }
    }
    return dmu_ds;
    }



