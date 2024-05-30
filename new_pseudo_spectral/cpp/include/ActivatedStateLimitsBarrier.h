#ifndef ACTIVATED_STATE_LIMITS_BARRIER_H
#define ACTIVATED_STATE_LIMITS_BARRIER_H

#include "ActivatedBarrier.h"
#include "Activation.h"
#include "StateInequalityConstraint.h"
#include <memory>
#include <cmath>
#include <Eigen/Dense>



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

    double compute_value(const VecX& x) override;
    VecX compute_derivative(const VecX& x) override;
    std::pair<VecX, MatX> compute_hessian(const VecX& x) override;

    VecX stateLimits;
    double c_cons;
    double k_cons;
    
private:
    // StateInequalityConstraint ineq_cons_ins;
    std::unique_ptr<StateInequalityConstraint> ineq_cons_ins;
    std::unique_ptr<Activation> activation_ins;
};


#endif // ACTIVATED_STATE_BARRIER_H