#ifndef BARRIERS_H
#define BARRIERS_H

#include <Eigen/Dense>
#include <iostream>

// Base class of barrier functions
class Barriers {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    Barriers() = default;

    Barriers(const double tau_inp) : tau(tau_inp) {}

    ~Barriers() = default;

    virtual double compute_value(const VecX& x) = 0;

    virtual VecX compute_derivative(const VecX& x) = 0;

    double tau = 1;
};

#endif // BARRIERS_H