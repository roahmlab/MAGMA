#ifndef ACTIVATED_PENALTY_AUG_LAG_H
#define ACTIVATED_PENALTY_AUG_LAG_H

#include <Eigen/Dense>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace pino = pinocchio;

// Base class for Augmented Lagrangian penalty methods
class ActivatedPenaltyAugLag {
public:
    using VecX = Eigen::VectorXd;
    using Vec3 = Eigen::Vector3d;
    using MatX = Eigen::MatrixXd;
    using Mat3 = Eigen::Matrix3d;
    using Model = pino::Model;
    using Data = pino::Data;
    
    ActivatedPenaltyAugLag(const Model& model_inp, const Data& data_inp) 
        : model(model_inp), data(data_inp) {}
    
    
        virtual ~ActivatedPenaltyAugLag() = default;
    
    // ALM-specific pure virtual methods
    virtual double compute_value_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& mu) = 0;
    
    virtual std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) = 0;
    virtual std::pair<VecX,VecX>get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H)  = 0;
        
    virtual VecX compute_multiplier_rhs(
        const VecX& x, const VecX& xd, const VecX& mu) = 0;

protected:
    const Model& model;
    mutable Data data;
};

#endif