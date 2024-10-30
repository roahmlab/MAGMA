#ifndef ACTIVATED_INPUT_LIMITS_BARRIER_H
#define ACTIVATED_INPUT_LIMITS_BARRIER_H

#include "ActivatedBarrier.h"
#include "Activation.h"
#include "StateInequalityConstraint.h"

#include <cmath>

class ActivatedInputLimitsBarrier : public ActivatedBarrier {

public:

    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    ActivatedInputLimitsBarrier() = default;
    
    ActivatedInputLimitsBarrier(const VecX& inputLimits_inp,
                                const double c_cons_inp,
                                const double k_cons_inp);

    ~ActivatedInputLimitsBarrier() = default;

    double compute_value(const VecX& u, const MatX& ud) override;
    MatX compute_derivative(const NecX& u, const MatX& ud) override;
    // compute hessian?


    VecX inputLimits;
    double c_cons;
    double k_cons;

private:

    std::unique_ptr<StateInequalityConstraint> ineq_cons_ins;
    std::unique_ptr<Activation> activation_ins;

};

#endif // ACTIVATED_INPUT_LIMITS_BARRIER_H