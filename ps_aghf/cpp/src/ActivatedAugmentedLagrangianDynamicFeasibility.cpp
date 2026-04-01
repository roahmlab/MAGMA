#include "ActivatedAugmentedLagrangianDynamicFeasibility.h"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea.hpp"

ActivatedAugmentedLagrangianDynamicFeasibility::ActivatedAugmentedLagrangianDynamicFeasibility(
    const Model& model_inp, 
    const Data& data_inp, 
    const double k_cons_inp,
    const double scaling_inp)
    : ActivatedPenaltyAugLag(model_inp, data_inp), 
      k_cons(k_cons_inp),
      k2(k_cons_inp),
      scaling(scaling_inp) {
    
    // N - M constraints where N = 2*model.nv (state dim), M = model.nv (control dim)
    num_constraints = model.nv;  //yhis might not hold for all systems
    total_constraints = num_constraints;

    
    
    std::cout << "Dynamic Feasibility Constraints:" << std::endl;
    std::cout << "  State dimension (N) = " << 2*model.nv << std::endl;
    std::cout << "  Control dimension (M) = " << model.nv << std::endl;
    std::cout << "  Number of constraints (N-M) = " << num_constraints << std::endl;
}

double ActivatedAugmentedLagrangianDynamicFeasibility::compute_value_with_multipliers(
    const VecX& x, 
    const VecX& xd, 
    const VecX& mu) {
    
    const VecX& q = x.head(model.nv);
    const VecX& v = x.tail(model.nv);
    const VecX& q_dot = xd.head(model.nv);
    const VecX& a = xd.tail(model.nv);
    
    // Compute H (mass matrix) and C (nonlinear effects)
    pino::crba(model, data, q);
    data.M.triangularView<Eigen::StrictlyLower>() = 
        data.M.transpose().triangularView<Eigen::StrictlyLower>();
    MatX H = data.M;
    
    pino::nonLinearEffects(model, data, q, v);
    VecX C = data.nle;
    
    // FD_0 = -H^(-1) * C
    VecX FD_0 = -H.inverse() * C;
    
    // Fd = [scaling * v; FD_0]
    // xd = [q̇; a]
    // ceq = Fc_dag * (xd - Fd) = [I, 0] * ([q̇; a] - [scaling*v; FD_0])
    //     = q̇ - scaling*v
    VecX ceq = q_dot - scaling * v;
    
    // L_dyn = 2*k_cons * μᵀ * ceq
    //std::cout << "computing value now, ceq is"<<ceq<< std::endl;
    double penalty = 2.0 * k_cons * mu.dot(ceq);
    
    return penalty;
}


/// THis is the standard variant
std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX>
ActivatedAugmentedLagrangianDynamicFeasibility::compute_derivatives_with_multipliers(
    const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
    const MatX& H, const MatX& H_dot, const VecX& C_dot) {
    if (!dynamics_data_set) {
        throw std::runtime_error("Dynamics data not set, needed for RHS computation! Call set_dynamics_data() first.");
    }
    // Dimension checks
    if (x.size() != 2 * model.nv || xd.size() != 2 * model.nv) {
        throw std::invalid_argument("State dimensions mismatch!");
    }
    if (mu.size() != num_constraints) {
        throw std::invalid_argument("Multiplier dimensions mismatch for dynamic feasibility!");
    }
    if (dFD_dq_cached.rows() != model.nv || dFD_dq_cached.cols() != model.nv) {
        throw std::invalid_argument("dFD_dq dimensions mismatch!");
    }
    if (dFD_dv_cached.rows() != model.nv || dFD_dv_cached.cols() != model.nv) {
        throw std::invalid_argument("dFD_dv dimensions mismatch!");
    }
    if (FD_0_cached.size() != model.nv) {
        throw std::invalid_argument("FD_0 dimensions mismatch!");
    }
    
    //cleaned
    const VecX& v = x.tail(model.nv);
    
    
    
    // Build Fc_dag = [I, 0] (N × 2N)
    MatX Fc_dag = MatX::Zero(model.nv, 2*model.nv);
    Fc_dag.leftCols(model.nv) = MatX::Identity(model.nv, model.nv);
    
    // Verify Fc_dag dimensions
    assert(Fc_dag.rows() == model.nv && Fc_dag.cols() == 2*model.nv);
    
    // Build Fd (2N × 1)
    VecX Fd = VecX::Zero(2*model.nv);
    Fd.head(model.nv) =  v;
    Fd.tail(model.nv) = FD_0_cached;
    
    assert(Fd.size() == 2*model.nv);
    
    // ceq = Fc_dag * (xd - Fd)
    // Dimensions: (N × 2N) * (2N × 1) = (N × 1)
    VecX ceq = Fc_dag * (xd - Fd);
    assert(ceq.size() == model.nv);
    
    // Build ∂Fd/∂x (2N × 2N)
    MatX dFd_dx = MatX::Zero(2*model.nv, 2*model.nv);
    
    // Top-left (N×N): ∂[scaling*v]/∂q = 0
    // Top-right (N×N): ∂[scaling*v]/∂v = scaling*I, This should work...?
    dFd_dx.block(0, model.nv, model.nv, model.nv) =  MatX::Identity(model.nv, model.nv);  
    dFd_dx.block(model.nv, 0, model.nv, model.nv) = dFD_dq_cached;
    dFd_dx.block(model.nv, model.nv, model.nv, model.nv) = dFD_dv_cached;
    
    assert(dFd_dx.rows() == 2*model.nv && dFd_dx.cols() == 2*model.nv);
    
    // ∂ceq/∂x = -Fc_dag * ∂Fd/∂x
    // Dimensions: (N × 2N) * (2N × 2N) = (N × 2N)
    MatX dceq_dx = -Fc_dag * dFd_dx;    
    assert(dceq_dx.rows() == model.nv && dceq_dx.cols() == 2*model.nv);
    
    // ∂L_dyn/∂x = 2*k_cons * μᵀ * ∂ceq/∂x
    // Dimensions: μᵀ is (1 × N), ∂ceq/∂x is (N × 2N)
    // Result: (1 × N) * (N × 2N) = (1 × 2N), then transpose to (2N × 1)
    VecX d_penalty_dx = 2.0 * k_cons * dceq_dx.transpose() * mu;
    assert(d_penalty_dx.size() == 2*model.nv);
    
    // ∂L_dyn/∂ẋ = 0 (no direct dependence)
    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);
    //std::cout<<"Are we computing this???"<<d_penalty_dx<<std::endl;
    return std::make_pair(d_penalty_dx, d_penalty_dxd);
}

// End of standard variant

// std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX>
// ActivatedAugmentedLagrangianDynamicFeasibility::compute_derivatives_with_multipliers(
//     const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
//     const MatX& H, const MatX& H_dot, const VecX& C_dot)
// {
//     if(!dynamics_data_set){
//         throw std::runtime_error("Dynamics data is required for RHS computation!");
//     }
//     const int nv = model.nv;

//     // Dimension checks
//     if (x.size() != 2 * nv || xd.size() != 2 * nv || xdd.size() != 2 * nv) {
//         throw std::invalid_argument("State dimensions mismatch!");
//     }
//     if (mu.size() != num_constraints) {
//         throw std::invalid_argument("Multiplier dimensions mismatch for dynamic feasibility!");
//     }
//     if (dFD_dq_cached.rows() != nv || dFD_dq_cached.cols() != nv) {
//         throw std::invalid_argument("dFD_dq dimensions mismatch!");
//     }
//     if (dFD_dv_cached.rows() != nv || dFD_dv_cached.cols() != nv) {
//         throw std::invalid_argument("dFD_dv dimensions mismatch!");
//     }
//     if (FD_0_cached.size() != nv) {
//         throw std::invalid_argument("FD_0 dimensions mismatch!");
//     }
//     const VecX& v = x.tail(nv);

//     const VecX& q_dot = xd.head(nv);
//     const VecX& a = xd.tail(nv);
//     const VecX& q_ddot = xdd.head(nv);

//     // ---- Build Fc_dag = [I, 0] ----
//     MatX Fc_dag = MatX::Zero(nv, 2 * nv);
//     Fc_dag.leftCols(nv) = MatX::Identity(nv, nv);

//     // ---- Build Fd = [scaling*v ; FD_0] ----   (IMPORTANT: scaling here)
//     VecX Fd = VecX::Zero(2 * nv);
//     Fd.head(nv) = scaling * v;
//     Fd.tail(nv) = FD_0_cached;

//     // ceq = Fc_dag * (xd - Fd) = q_dot - scaling*v
//     VecX ceq = Fc_dag * (xd - Fd);  // size nv


//     // ---- Linear ALM part  ----
//     // Build ∂Fd/∂x
//     MatX dFd_dx = MatX::Zero(2 * nv, 2 * nv);

//     // d(scailing*v)/dq = 0
//     // d(scailing*v)/dv = scaling*I
//     dFd_dx.block(0, nv, nv, nv) = scaling * MatX::Identity(nv, nv);

//     // FD_0 pieces
//     dFd_dx.block(nv, 0, nv, nv)  = dFD_dq_cached;
//     dFd_dx.block(nv, nv, nv, nv) = dFD_dv_cached;

//     // ∂ceq/∂x = -Fc_dag * ∂Fd/∂x
//     MatX dceq_dx = -Fc_dag * dFd_dx;  // (nv x 2nv)

//     // ∂(2*k_cons*mu^T*ceq)/∂x
//     VecX d_penalty_dx = 2.0 * k_cons * dceq_dx.transpose() * mu; // (2nv)


//     // ---- Quadratic part: L_quad = k2 * ||ceq||^2 ----
//     // Add ∂L_quad/∂x:
//     // d/dq = 0
//     // d/dv = -2*k2*scaling*ceq
//     d_penalty_dx.tail(nv).noalias() += (-2.0 * k2 * scaling) * ceq;


//     VecX d_dt_d_penalty_dxd = VecX::Zero(2 * nv);
//     VecX ceq_dot = q_ddot - scaling * a;
//     d_dt_d_penalty_dxd.head(nv).noalias() = 2.0 * k2 * ceq_dot;


//     return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);

// }

std::pair<ActivatedPenaltyAugLag::VecX, ActivatedPenaltyAugLag::VecX>
ActivatedAugmentedLagrangianDynamicFeasibility::get_dL_dx_dL_dxd(
    const VecX& x, 
    const VecX& xd, 
    const VecX& mu,
    const MatX& H) {
    //ignored for now
    if (mu.size() != num_constraints) {
        throw std::invalid_argument("Multiplier dimensions mismatch for dynamic feasibility!");
    }
    //use this in interpolation penalty stuff
    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    
    // ∂ceq/∂v = -scaling * I
    d_penalty_dx.tail(model.nv) = -2.0 * k_cons * scaling * mu;
    
    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);
    
    return std::make_pair(d_penalty_dx, d_penalty_dxd);
}

ActivatedPenaltyAugLag::VecX
ActivatedAugmentedLagrangianDynamicFeasibility::compute_multiplier_rhs(
    const VecX& x, const VecX& xd, const VecX& mu) {
    
    if (!dynamics_data_set) {
        throw std::runtime_error("Dynamics data not set, needed for multiplier RHS! Call set_dynamics_data() first.");
    }
    
    const VecX& v = x.tail(model.nv);
  
    
    // Build Fc_dag = [I, 0] (N × 2N)
    MatX Fc_dag = MatX::Zero(model.nv, 2*model.nv);
    Fc_dag.leftCols(model.nv) = MatX::Identity(model.nv, model.nv);
    
    // Build Fd = [scaling*v; FD_0] (2N × 1)
    VecX Fd = VecX::Zero(2*model.nv);
    Fd.head(model.nv) = scaling * v;
    Fd.tail(model.nv) = FD_0_cached;
    
    // ceq = Fc_dag * (xd - Fd)
    VecX ceq = Fc_dag * (xd - Fd);
    
    // dμ/ds = inv(Gc_mu) * ∂L'/∂μ
    // where ∂L'/∂μ = 2*k_cons*ceq
    // and inv(Gc_mu) = (1/k_cons)*I
    //
    // Therefore: dμ/ds = (1/k_cons) * 2*k_cons*ceq = 2*ceq
    //std::cout<<"are we doing the MULTIPLIERS?"<<std::endl;
    VecX dmu_ds = 2.0 * ceq;//-> inverse metric mutliplication priced in

    //std::cout<<"XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX"<<std::endl;

    return dmu_ds;
}