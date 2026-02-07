#ifndef STATE_LIMITS_BARRIER_H
#define STATE_LIMITS_BARRIER_H

#include "Barriers.h"

class StateLimitsBarrier : public Barriers {
public:
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    StateLimitsBarrier() = default;

    StateLimitsBarrier(const VecX& stateLimitsLower_inp, 
                       const VecX& stateLimitsUpper_inp, 
                       const double tau_inp);

    ~StateLimitsBarrier() = default;

    double compute_value(const VecX& x) override;

    VecX compute_derivative(const VecX& x) override;

    VecX stateLimitsLower;
    VecX stateLimitsUpper;
};

#endif // STATE_LIMITS_BARRIER_H