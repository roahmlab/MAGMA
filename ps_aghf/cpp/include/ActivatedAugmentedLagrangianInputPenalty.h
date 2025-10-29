#ifndef ACTIVATED_AUGMENTED_LAGRANGIAN_INPUT_PENALTY_H
#define ACTIVATED_AUGMENTED_LAGRANGIAN_INPUT_PENALTY_H

#include "ActivatedPenaltyAugLag.h"
#include "TanhActivation.h"


class ActivatedAugmentedLagrangianInputPenalty : public ActivatedPenaltyAugLag{
    public:
    //Constructor
    ActivatedAugmentedLagrangianInputPenalty(
        const Model& model_inp,
        const Data& data_inp,
        const VecX& inputLimitsLower_inp,
        const VecX& inputLimitsUpper_inp,
        const double c_cons_inp,
        const double k_cons_inp);

    //Override base class
    double compute_value_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& mu) override;
    
    std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) override;

    
    // New methods that handle ALM updoots
   std::pair<VecX,VecX>get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H)  override;
    
    VecX compute_multiplier_rhs(
        const VecX& x, const VecX& xd, const VecX& mu) override;
    
    
    private:
    VecX inputLimitsLower, inputLimitsUpper;
    double c_cons, k_cons;
    std::unique_ptr<TanhActivation> activation_ins;
    VecX compute_constraint_gradient(
        int joint_idx, int sign, const MatX& du_dq, const MatX& du_dv);
    
    double compute_constraint_rate(
        int joint_idx, int sign, const VecX& du_dt);
};

#endif