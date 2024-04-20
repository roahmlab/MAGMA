#ifndef SPHERE_INEQUALITY_CONSTRAINT_H
#define SPHERE_INEQUALITY_CONSTRAINT_H

#include <Eigen/Dense>
#include <iostream>

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/frames.hpp"

namespace pino = pinocchio;

class SphereInequalityConstraint {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;
    using Vec3 = Eigen::Vector3d;
    using Model = pino::Model;

    SphereInequalityConstraint() = default;

    SphereInequalityConstraint(const Model& model_inp);

    ~SphereInequalityConstraint() = default;

    double compute_value(double R, const VecX& FK, const VecX& obs_center);
    VecX compute_derivative(const VecX& FK, 
                            const VecX& obs_center, 
                            const MatX& frame_position_jacobian);
    Model model;

};

#endif // SPHERE_INEQUALITY_CONSTRAINT_H