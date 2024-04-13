#ifndef INEQUALITY_CONSTRAINT_H
#define INEQUALITY_CONSTRAINT_H

#include <Eigen/Dense>
#include <iostream>

class InequalityConstraint {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    InequalityConstraint() = default;

    ~InequalityConstraint() = default;

    virtual double compute_value(double x, double x_min, double x_max) = 0;
    virtual double compute_derivative(double x, double x_min, double x_max) = 0;
    

}

#endif // INEQUALITY_CONSTRAINT_H