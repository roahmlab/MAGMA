#ifndef ACTIVATED_STATE_LIMITS_BARRIER_H
#define ACTIVATED_STATE_LIMITS_BARRIER_H

#include "ActivatedBarrier.h"
#include "Activation.h"
#include "StateInequalityConstraint.h"
#include "TanhActivation.h"
#include "LowerDifferenceInequalityConstraint.h"
#include "UpperDifferenceInequalityConstraint.h"
#include <memory>
#include <cmath>
#include <Eigen/Dense>

class ActivatedStateLimitsBarrier : public ActivatedBarrier {
public:

    ActivatedStateLimitsBarrier() = default;

    ActivatedStateLimitsBarrier(const VecX& stateLimits_inp,
                                const double c_cons_inp,
                                const double k_cons_inp);

    ~ActivatedStateLimitsBarrier() = default;

    double compute_value(const VecX& x, const VecX& xd) override;

    std::pair<VecX, VecX> compute_derivative(const VecX& x, 
                                             const VecX& xd,
                                             const VecX& xdd,
                                             const MatX& D,
                                             const MatX& D_dot,
                                             const VecX& C_dot) override;
                                             
    std::pair<VecX, MatX> compute_hessian(const VecX& x, const VecX& xd) override;

    VecX stateLimits;
    double c_cons;
    double k_cons;
    
private:
    // StateInequalityConstraint ineq_cons_ins;
    std::unique_ptr<StateInequalityConstraint> ineq_cons_ins;
    std::unique_ptr<Activation> activation_ins;
};


#endif // ACTIVATED_STATE_BARRIER_H