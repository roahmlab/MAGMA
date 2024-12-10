#ifndef ACTIVATED_BARRIER_H
#define ACTIVATED_BARRIER_H

#include <Eigen/Dense>
#include <iostream>

// #include "Activation.h"
#include "InequalityConstraint.h"

// Base class for a barrier function that utilizes an activation function
// Mathematically, the barrier look like k_cons * g_i(X_s)^2 * S( g_i(X_s) )
class ActivatedBarrier {

public:

    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    ActivatedBarrier() = default;

    ~ActivatedBarrier() = default;

    virtual double compute_value(const VecX& x, const VecX& xd) = 0;

    virtual std::pair<VecX, VecX> compute_derivative(const VecX& x, 
                                                     const VecX& xd,
                                                     const VecX& xdd,
                                                     const MatX& D,
                                                     const MatX& D_dot,
                                                     const VecX& C_dot) = 0;

    virtual std::pair<VecX, MatX> compute_hessian(const VecX& x, const VecX& xd) = 0;

// private:
//     Activation activation_ins;
//     InequalityConstraint ineq_cons_ins;

};

#endif // ACTIVATED_BARRIER_H
