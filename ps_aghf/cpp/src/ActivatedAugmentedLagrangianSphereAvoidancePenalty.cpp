#include "ActivatedAugmentedLagrangianSphereAvoidancePenalty.h"



#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"

ActivatedAugmentedLagrangianSphereAvoidancePenalty::ActivatedAugmentedLagrangianSphereAvoidancePenalty(
    const Model& model_inp, const Data& data_inp, const double k_cons_inp, const double c_cons_inp, 
    const MatX& obstaclesInfo)
    : ActivatedPenaltyAugLag(model_inp, data_inp){
        k_cons = k_cons_inp;
        c_cons = c_cons_inp;
        num_obstacles = obstaclesInfo.rows();

        if (obstaclesInfo.cols() != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
        }

        obstacleCenters.resize(num_obstacles);
        obstacleRadii.resize(num_obstacles);

        for (size_t i = 0; i < num_obstacles; i++) {
        obstacleCenters(i) = obstaclesInfo.block(i, 0, 1, 3).transpose();
        obstacleRadii(i) = obstaclesInfo(i, 3);
        }   

        activation_ins = std::make_unique<TanhActivation>(c_cons_inp);
        sphere_ineq_cons = std::make_unique<SphereInequalityConstraint>(model_inp);

        num_active_frames = model.joints.size() - 1;  // Should be 2 for double pendulum
        total_constraints = num_active_frames * num_obstacles;  // Should be 2 × 1 = 2
        
        std::cout << "Using model.joints.size() = " << model.joints.size() << std::endl;
        std::cout << "num_active_frames = " << num_active_frames << std::endl;
        std::cout << "total_constraints = " << total_constraints << std::endl;
    }

double ActivatedAugmentedLagrangianSphereAvoidancePenalty::compute_value_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& mu) {
        const VecX& q = x.head(model.nv);

        pino::forwardKinematics(model,data,q);
        pino::updateFramePlacements(model,data);

        double total_penalty = 0;
        int constraint_idx = 0;
        for (int i = 1; i < model.joints.size(); i++){
            auto frameId = i;
            const Vec3 frame_position = data.oMi[frameId].translation();

            
            
            for (int j = 0; j< num_obstacles; j++){
                // Constraint: g = radius - ||frame_pos - obstacle_center||
                double g = sphere_ineq_cons->compute_value(
                    obstacleRadii(j), frame_position, obstacleCenters(j)
                );
                double S_g = activation_ins->compute_value(g);
                double smooth_relu = g*S_g;
                double mu_val = mu(constraint_idx);

                // ALM terms: μ*smooth_relu(g) + k_cons*smooth_relu(g)²
                total_penalty += mu_val * smooth_relu + k_cons * smooth_relu * smooth_relu;
                constraint_idx++;

            }
        }
        return total_penalty;
    }

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX>
ActivatedAugmentedLagrangianSphereAvoidancePenalty::compute_derivatives_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
    const MatX& H, const MatX& H_dot, const VecX& C_dot) {
    
    
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    int actual_constraints = 0;
    for (int i = 1; i < model.joints.size(); i++) {
        // Count frames that will actually be processed (same logic as main loop)
        if (i > 1) {
            // We can't check frame positions here since we haven't computed forward kinematics yet
            // So for now, let's just count all frames
        }
        actual_constraints += num_obstacles;
    }

    //std::cout << "Calculated actual_constraints: " << actual_constraints << std::endl;

    // Use actual_constraints instead of total_constraints for now
    if (mu.size() != actual_constraints) {
        //std::cout << "Expected: " << actual_constraints << ", Got: " << mu.size() << std::endl;
        throw std::invalid_argument("Multiplier dimensions mismatch! Debug Print");
}
    // if (mu.size() != total_constraints) {
    //     throw std::invalid_argument("Multiplier dimensions mismatch!"); quite an inelegant check, if i do say so myself
    // }

    const VecX& q = x.head(model.nv);
    const VecX& v = x.tail(model.nv);
    const VecX& q_dot = xd.head(model.nv);
    const VecX& a_dot = xdd.tail(model.nv);

    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);

    Data::Matrix6x J(6, model.nv);
    MatX frame_position_jacobian(3, model.nv);
    
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);
    
    int constraint_idx = 0;

    for (int i = 1; i < model.joints.size(); i++) {
        auto frameId = i;
        const Vec3 frame_position = data.oMi[frameId].translation();
        //std::cout << "In compute_derivatives_with_multiplier, Joint " << i << " position: " << frame_position.transpose() << std::endl;

        // Skip repeated frames
        

        // Compute frame Jacobian
        J.setZero();
        pino::getJointJacobian(model, data, frameId, pino::LOCAL_WORLD_ALIGNED, J);
        frame_position_jacobian = J.topRows(3);

        for (int j = 0; j < num_obstacles; j++) {
            // Constraint value
            double g = sphere_ineq_cons->compute_value(
                obstacleRadii(j), frame_position, obstacleCenters(j));
            
            // Activation functions
            double S_g = activation_ins->compute_value(g);
            double dS_dg = activation_ins->compute_derivative(g);
            double d2S_dg2 = activation_ins->compute_hessian(g);
            //std::cout << " In compute_derivatives_with_multiplier, Constraint " << constraint_idx << ": g=" << g << ", S_g=" << S_g << ", smooth_relu=" << (g * S_g) << std::endl;
            // Derived quantities
            double mu_val = mu(constraint_idx);
            double smooth_relu = g * S_g;
            double combined_deriv = S_g + g * dS_dg;  // [S(g) + g * dS/dg]
            double dsmooth_relu_dg = S_g + g * dS_dg;
            
            // Constraint gradient ∂g/∂x
            VecX dg_dx = sphere_ineq_cons->compute_derivative(
                frame_position, obstacleCenters(j), frame_position_jacobian);
           
           
            // ∂g/∂ẋ - constraint gradient w.r.t. velocities, this should be zero right?
            VecX dg_dxd = VecX::Zero(2 * model.nv);
            

            // === CONSTRAINT RATE ===
            VecX frame_velocity = frame_position_jacobian * v;  // ∂FK/∂q · q̇
            Vec3 relative_pos = frame_position - obstacleCenters(j);

            double g_dot = -2.0 * relative_pos.dot(frame_velocity); // -2(FK - p_obs)ᵀ · ∂FK/∂q · q̇
            
            
            // ∂L_aug/∂x = μ*[S(g) + g*dS/dg]*∂g/∂x + 2k*smooth_relu(g)*[S(g) + g*dS/dg]*∂g/∂x
            VecX force = (mu_val * combined_deriv + 
                         2*k_cons * smooth_relu * combined_deriv) * dg_dx;
            d_penalty_dx += force;
            
            // For d/dt[∂L_aug/∂ẋ], we need ∂g/∂ẋ and ġ
            // ∂g/∂ẋ: constraint gradient w.r.t. velocities
            // VecX dg_dxd = VecX::Zero(2 * model.nv);
            // dg_dxd.head(model.nv) = frame_position_jacobian.transpose() * 
            //                         (frame_position - obstacleCenters(j)).normalized() * (-1.0);
            // Note: sphere constraint doesn't directly depend on accelerations, so dg_dxd.tail() = 0
            
            // Constraint rate ġ
            // VecX frame_velocity = frame_position_jacobian * v;
            // Vec3 relative_pos = frame_position - obstacleCenters(j);
            // double dist = relative_pos.norm();
            // double g_dot = 0.0;
            // if (dist > 1e-12) {
            //     g_dot = -relative_pos.dot(frame_velocity) / dist;
            // }
            

            // === ANALYTICAL ∂L_aug/∂ẋ (from your MATLAB) ===
            // dL_aug_dxd_ana = mu * dsmooth_relu_dg * dg_dxd + 2*k_cons * smooth_relu * dsmooth_relu_dg * dg_dxd
            // VecX dL_aug_dxd_contribution = (mu_val * dsmooth_relu_dg + 
            //                               2*k_cons * smooth_relu * dsmooth_relu_dg) * dg_dxd;
            // // Second derivative of activation
            // double d2smooth_relu_dg_dt = 2*dsmooth_relu_dg + g_dot * (dS_dg + g * d2S_dg2);
            // VecX dt_dg_dxd = VecX::Zero(2 * model.nv);
            // // d/dt[∂L_aug/∂ẋ] terms
            // VecX dt_dL_aug_dxd_contribution = 
            //     // mu * d2smooth_relu_dg_dt * dg_dxd
            //     mu_val * d2smooth_relu_dg_dt * dg_dxd +
            //     // mu * dsmooth_relu_dg * dt_dg_dxd  
            //     mu_val * dsmooth_relu_dg * dt_dg_dxd +
            //     // 2*k_cons * (g_dot * dsmooth_relu_dg^2 * dg_dxd + smooth_relu * d2smooth_relu_dg_dt * dg_dxd + smooth_relu * dsmooth_relu_dg * dt_dg_dxd)
            //     2*k_cons * (g_dot * dsmooth_relu_dg * dsmooth_relu_dg * dg_dxd + 
            //                smooth_relu * d2smooth_relu_dg_dt * dg_dxd + 
            //                smooth_relu * dsmooth_relu_dg * dt_dg_dxd);
            
            // d_dt_d_penalty_dxd += dt_dL_aug_dxd_contribution;
            constraint_idx++;
        }




    }

    return std::make_pair(d_penalty_dx, VecX::Zero(2 * model.nv));

}

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX>
ActivatedAugmentedLagrangianSphereAvoidancePenalty::get_dL_dx_dL_dxd(
    const VecX& x, const VecX& xd, const VecX& mu,
    const MatX& H) {
    
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    
    int actual_constraints = 0;
    for (int i = 1; i < model.joints.size(); i++) {
        actual_constraints += num_obstacles;
    }

    if (mu.size() != actual_constraints) {
        throw std::invalid_argument("Multiplier dimensions mismatch! Debug Print");
    }

    const VecX& q = x.head(model.nv);
    const VecX& v = x.tail(model.nv);

    pino::computeJointJacobians(model, data, q);
    pino::updateFramePlacements(model, data);

    Data::Matrix6x J(6, model.nv);
    MatX frame_position_jacobian(3, model.nv);
    
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);  // Stays zero - no velocity dependence
    
    int constraint_idx = 0;

    for (int i = 1; i < model.joints.size(); i++) {
        auto frameId = i;
        const Vec3 frame_position = data.oMi[frameId].translation();

        // Compute frame Jacobian
        J.setZero();
        pino::getJointJacobian(model, data, frameId, pino::LOCAL_WORLD_ALIGNED, J);
        frame_position_jacobian = J.topRows(3);

        for (int j = 0; j < num_obstacles; j++) {
            // Constraint value
            double g = sphere_ineq_cons->compute_value(
                obstacleRadii(j), frame_position, obstacleCenters(j));
            
            // Activation functions
            double S_g = activation_ins->compute_value(g);
            double dS_dg = activation_ins->compute_derivative(g);
            
            // Derived quantities
            double mu_val = mu(constraint_idx);
            double smooth_relu = g * S_g;
            double combined_deriv = S_g + g * dS_dg;  // [S(g) + g * dS/dg]
            
            // Constraint gradient ∂g/∂x
            VecX dg_dx = sphere_ineq_cons->compute_derivative(
                frame_position, obstacleCenters(j), frame_position_jacobian);
            
            // ∂L_aug/∂x = μ*[S(g) + g*dS/dg]*∂g/∂x + 2k*smooth_relu(g)*[S(g) + g*dS/dg]*∂g/∂x
            VecX force = (mu_val * combined_deriv + 
                         2*k_cons * smooth_relu * combined_deriv) * dg_dx;
            d_penalty_dx += force;
            
            constraint_idx++;
        }
    }

    return std::make_pair(d_penalty_dx, d_penalty_dxd);
}




ActivatedPenaltyAugLag::VecX
ActivatedAugmentedLagrangianSphereAvoidancePenalty::compute_multiplier_rhs(
    const VecX& x, const VecX& xd, const VecX& mu) {
        const VecX& q = x.head(model.nv);
        //std::cout << "q is "<< q << std::endl;
        Data::Matrix6x J(6, model.nv);
        pino::forwardKinematics(model, data, q);
        pino::computeJointJacobians(model, data, q);
        pino::updateFramePlacements(model, data);
        
        // pino::updateFramePlacements(model, data);
        // ADD: Compute joint placements specifically
        

        VecX dmu_ds = VecX::Zero(total_constraints);
        int constraint_idx = 0;

        for (int i = 1; i < model.joints.size(); i++) {
            auto frameId = i;
            const Vec3 frame_position = data.oMi[frameId].translation();
            J.setZero();
            pino::getJointJacobian(model, data, frameId, pino::LOCAL_WORLD_ALIGNED, J);

            //std::cout << "In multiplier_rhs,Joint " << i << " position: " << frame_position.transpose() << std::endl;
            
            for (int j = 0; j < num_obstacles; j++) {
                double g = sphere_ineq_cons->compute_value(
                    obstacleRadii(j), frame_position, obstacleCenters(j));
                double S_g = activation_ins->compute_value(g);
                //std::cout << " In sphere obstacle avoidance, Constraint " << constraint_idx << ": g=" << g << ", S_g=" << S_g << ", smooth_relu=" << (g * S_g) << std::endl;
                
                dmu_ds(constraint_idx) = g * S_g ;  // smooth_relu(g)
                constraint_idx++;
            }
        }
    return dmu_ds;
}