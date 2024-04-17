#ifndef SPHERE_INEQUALITY_CONSTRAINT_H
#define SPHERE_INEQUALITY_CONSTRAINT_H

#include <Eigen/Dense>
#include <iostream>

// class SphereInequalityConstraint : public InequalityConstraint {
// public:
//     using VecX = Eigen::VectorXd;
//     using MatX = Eigen::MatrixXd;

//     SphereInequalityConstraint() = default;

//     ~SphereInequalityConstraint() = default;

//     double compute_value(double R, const VecX& FK, const VecX& obs_center) override;
//     VecX compute_derivative(const VecX& FK, 
//                             const VecX& obs_center, 
//                             const MatX& frame_position_jacobian) override;

// };

class SphereInequalityConstraint {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    SphereInequalityConstraint() = default;

    ~SphereInequalityConstraint() = default;

    double compute_value(double R, const VecX& FK, const VecX& obs_center);
    VecX compute_derivative(const VecX& FK, 
                            const VecX& obs_center, 
                            const MatX& frame_position_jacobian);

};

#endif // SPHERE_INEQUALITY_CONSTRAINT_H