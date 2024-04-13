#ifndef UPPER_DIFFERENCE_INEQUALITY_CONSTRAINT_H
#define UPPER_DIFFERENCE_INEQUALITY_CONSTRAINT_H

#include <Eigen/Dense>
#include <iostream>

class UpperDifferenceInequalityConstraint : public InequalityConstraint {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    UpperDifferenceInequalityConstraint() = default;

    ~UpperDifferenceInequalityConstraint() = default;

    double compute_value(double x, double x_max) override;
    double compute_derivative(double x, double x_max) override;

}

#endif // UPPER_DIFFERENCE_INEQUALITY_CONSTRAINT_H