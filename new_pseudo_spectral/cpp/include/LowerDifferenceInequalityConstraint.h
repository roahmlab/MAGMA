#ifndef LOWER_DIFFERENCE_INEQUALITY_CONSTRAINT_H
#define LOWER_DIFFERENCE_INEQUALITY_CONSTRAINT_H

#include <Eigen/Dense>
#include <iostream>

class LowerDifferenceInequalityConstraint : public InequalityConstraint {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    LowerDifferenceInequalityConstraint() = default;

    ~LowerDifferenceInequalityConstraint() = default;

    double compute_value(double x, double x_min) override;
    double compute_derivative(double x, double x_min) override;

}

#endif // LOWER_DIFFERENCE_INEQUALITY_CONSTRAINT_H