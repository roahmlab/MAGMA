#ifndef ACTIVATED_AUGMENTED_LAGRANGIAN_STATE_CONSTRAINTS_H
#define ACTIVATED_AUGMENTED_LAGRANGIAN_STATE_CONSTRAINTS_H

#include "ActivatedPenaltyAugLag.h"
#include "TanhActivation.h"
#include "LowerDifferenceInequalityConstraint.h"
#include "UpperDifferenceInequalityConstraint.h"

class ActivatedAugmentedLagrangianStateConstraints : public ActivatedPenaltyAugLag{
    public:
    ActivatedAugmentedLagrangianStateConstraints(
        const Model& model_inp, const Data& data_inp,
        const VecX& stateLimitsLower_inp, const VecX& stateLimitsUpper_inp,
        const double c_cons_inp, const double k_cons_inp);

    double compute_value_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& mu) override;

    std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) override;

    std::pair<VecX,VecX>get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H)  override;

    VecX compute_multiplier_rhs(
        const VecX& x, const VecX& xd, const VecX& mu) override;
    
    
    
    private:
    VecX stateLimitsLower;
    VecX stateLimitsUpper;
    double c_cons;
    double k_cons;
    double k_cons_original;
    double k_cons_max = 1e6;
    double adaptation_factor = 1.5;
    int check_interval = 100;  // Check every N RHS calls
    int rhs_call_count = 0;
    VecX k_cons_upper;        // Per-constraint penalty parameters for upper bounds
    VecX k_cons_lower;        // Per-constraint penalty parameters for lower bounds  
    VecX prev_g_values_upper; // Previous constraint values for upper bounds
    VecX prev_g_values_lower; // Previous constraint values for lower bounds
    
    std::unique_ptr<TanhActivation> activation_ins;
    std::unique_ptr<LowerDifferenceInequalityConstraint> lower_cons;
    std::unique_ptr<UpperDifferenceInequalityConstraint> upper_cons;
    void maybe_update_k_cons(const VecX& x) const;
};

#endif



