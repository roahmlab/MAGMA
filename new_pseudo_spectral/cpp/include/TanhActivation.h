#ifndef TANH_ACTIVATION_H
#define TANH_ACTIVATION_H

#include "Activation.h"

class TanhActivation : public Activation {
public:
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    TanhActivation() = default;

    TanhActivation(const double c_inp);

    ~TanhActivation() = default;

    double compute_value(const VecX& x) override;

    VecX compute_derivative(const VecX& x) override;

    double c_constant = 1; 
};

#endif // TANH_ACTIVATION_H