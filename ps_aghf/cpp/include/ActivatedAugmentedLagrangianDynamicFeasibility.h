#ifndef ACTIVATED_AUGMENTED_LAGRANGIAN_DYNAMIC_FEASIBILITY_H
#define ACTIVATED_AUGMENTED_LAGRANGIAN_DYNAMIC_FEASIBILITY_H

#include "ActivatedPenaltyAugLag.h"
#include <iostream>

class ActivatedAugmentedLagrangianDynamicFeasibility : public ActivatedPenaltyAugLag {
public:
    ActivatedAugmentedLagrangianDynamicFeasibility(
        const Model& model_inp, 
        const Data& data_inp, 
        const double k_cons_inp,
        const double scaling_inp);

    // Setter to cache dynamics data from main loop, base class was a bad idea
    void set_dynamics_data(const MatX& dFD_dq, const MatX& dFD_dv, const VecX& FD_0) {
        this->dFD_dq_cached = dFD_dq;
        this->dFD_dv_cached = dFD_dv;
        this->FD_0_cached = FD_0;
        dynamics_data_set = true;
    }

    double compute_value_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& mu) override;

    std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) override;

    std::pair<VecX, VecX> get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H) override;

    VecX compute_multiplier_rhs(
        const VecX& x, const VecX& xd, const VecX& mu) override;

private:
    double k_cons;
    double k2;
    double scaling;
    int num_constraints;  // N - M 
    int total_constraints;
    
    // Cached dynamics data
    MatX dFD_dq_cached;
    MatX dFD_dv_cached;
    VecX FD_0_cached;    
    bool dynamics_data_set = false;    
    // Helper to compute Fc_dag * (xd - Fd)
    VecX compute_constraint_violation(
        const VecX& xd,
        const VecX& q_dot,
        const VecX& FD_0,
        const double scaling) const;
};

#endif