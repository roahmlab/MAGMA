#ifndef ACTIVATED_SPHERE_AVOIDANCE_BARRIER
#define ACTIVATED_SPHERE_AVOIDANCE_BARRIER

// #include <Eigen/Dense>
#include "ActivatedBarrier.h"
#include "SphereInequalityConstraint.h"
#include "TanhActivation.h"
#include <memory>
#include <unsupported/Eigen/KroneckerProduct> 
#include <unsupported/Eigen/CXX11/Tensor>

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/frames.hpp"

namespace pino = pinocchio;

class ActivatedSphereAvoidanceBarrier : public ActivatedBarrier {
public:
    using Model = pino::Model;
    using Data = pino::Data;
    using Vec3 = Eigen::Vector3d;

    ActivatedSphereAvoidanceBarrier() = default;
    ActivatedSphereAvoidanceBarrier(const Model& model_inp, 
                                    const Data& data_inp, 
                                    const double k_cons_inp, 
                                    const double c_cons_inp,
                                    const MatX& obstaclesInfo);
    
    ~ActivatedSphereAvoidanceBarrier() = default;

    double compute_value(const VecX& x, const VecX& xd) override;

    std::pair<VecX, VecX> compute_derivative(const VecX& x, 
                                             const VecX& xd,
                                             const VecX& xdd,
                                             const MatX& D,
                                             const MatX& D_dot,
                                             const VecX& C_dot) override;
                                             
    std::pair<VecX, MatX> compute_hessian(const VecX& x, const VecX& xd) override; //return both jacobian and hessian

    Model model;
    Data data;
    // SphereInequalityConstraint sphere_ineq_cons;
    std::unique_ptr<SphereInequalityConstraint> sphere_ineq_cons;
    std::unique_ptr<Activation> activation_ins;

    double c_cons;
    double k_cons;
    int num_obstacles = 0;
    Eigen::Array<Vec3, 1, Eigen::Dynamic> obstacleCenters;
    Eigen::Array<double, 1, Eigen::Dynamic> obstacleRadii;    

};

#endif // ACTIVATED_SPHERE_AVOIDANCE_BARRIER