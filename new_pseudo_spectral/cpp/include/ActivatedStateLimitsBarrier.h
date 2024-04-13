#ifndef ACTIVATED_STATE_LIMITS_BARRIER_H
#define ACTIVATED_STATE_LIMITS_BARRIER_H

#include "ActivatedBarrier.h"
#include "Activation.h"
#include "InequalityConstraint.h"
#include "Activation.h"


class ActivatedStateLimitsBarrier : public ActivatedBarrier {
public:
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    ActivatedStateLimitsBarrier() = default;

    ActivatedStateLimitsBarrier(const VecX& stateLimits_inp,
                                const double c_cons_inp,
                                const double k_cons_inp);

    ~ActivatedStateLimitsBarrier() = default;

    double compute_value(const VecX& x);
    VecX compute_derivative(const VecX& x);

    VecX stateLimits;
    double c_cons;
    double k_cons;

private:
    InequalityConstraint ineq_cons_ins;
    Activation activation_ins;
}


#endif // ACTIVATED_STATE_BARRIER_H