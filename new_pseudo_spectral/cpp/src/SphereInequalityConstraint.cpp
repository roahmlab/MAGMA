#ifndef SPHERE_INEQUALITY_CONSTRAINT_CPP
#define SPHERE_INEQUALITY_CONSTRAINT_CPP

#include <Eigen/Dense>
#include <iostream>

#include "SphereInequalityConstraint.h"

SphereInequalityConstraint::SphereInequalityConstraint(const Model& model_inp) : model(model_inp) {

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
    Vec3 distance = FK - obs_center;
    VecX result = VecX::Zero(2 * model.nv);
    result.head(model.nv) = - 2.0 * frame_position_jacobian.transpose() * distance;
    return result;
}

#endif // SPHERE_INEQUALITY_CONSTRAINT_CPP