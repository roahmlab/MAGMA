#ifndef SPHERE_INEQUALITY_CONSTRAINT_CPP
#define SPHERE_INEQUALITY_CONSTRAINT_CPP

#include <Eigen/Dense>
#include <iostream>

#include "SphereInequalityConstraint.h"

SphereInequalityConstraint::SphereInequalityConstraint(const Model& model_inp) : 
    model(model_inp) {

    // model.nv print for SphereIequalityConstraint
    // std::cout << "SphereIequalityConstraint model.nv: " << model.nv << std::endl;
}

double SphereInequalityConstraint::compute_value(double R, const VecX& FK, const VecX& obs_center) {
    double ineq_val;
    VecX diff = FK - obs_center;
    ineq_val = pow(R, 2) - pow( diff.norm(), 2 );
    return ineq_val;
}

Eigen::VectorXd SphereInequalityConstraint::compute_derivative(const VecX& FK, 
                                                    const VecX& obs_center, 
                                                    const MatX& frame_position_jacobian) {
    // print inputs to the function
    // std::cout << "FK: " << FK.transpose() << std::endl;
    // std::cout << "obs_center: " << obs_center.transpose() << std::endl;
    // std::cout << "frame_position_jacobian: " << frame_position_jacobian << std::endl;

    Vec3 distance = FK - obs_center;
    // std::cout << "distance: " << distance.transpose() << std::endl;
    // std::cout << "model.nv: " << model.nv << std::endl;
    VecX result = VecX::Zero(2 * model.nv);
    // std::cout << "result: " << result.transpose() << std::endl;
    result.head(model.nv) = - 2.0 * frame_position_jacobian.transpose() * distance;

    // result.head(model.nv) = - 4.0 * frame_position_jacobian.transpose() * distance * distance.norm();

    // std::cout << "result: " << result.transpose() << std::endl;
    return result;
}

#endif // SPHERE_INEQUALITY_CONSTRAINT_CPP