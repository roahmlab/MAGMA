#ifndef ACTIVATED_AUGMENTED_LAGRANGIAN_SPHERE_AVOIDANCE_PENALTY_H
#define ACTIVATED_AUGMENTED_LAGRANGIAN_SPHERE_AVOIDANCE_PENALTY_H

#include "ActivatedPenaltyAugLag.h"
#include "TanhActivation.h"
#include "SphereInequalityConstraint.h"

class ActivatedAugmentedLagrangianSphereAvoidancePenalty : public ActivatedPenaltyAugLag {
public:
  using Model = pino::Model;
  using Data = pino::Data;
  using Vec3 = Eigen::Vector3d;
  using VecX = Eigen::VectorXd;
  using MatX = Eigen::MatrixXd;
    ActivatedAugmentedLagrangianSphereAvoidancePenalty(
        const Model& model_inp, const Data& data_inp,
        const double k_cons_inp, const double c_cons_inp,
        const MatX& obstaclesInfo);

    double compute_value_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& mu) override;

    std::pair<VecX, VecX> compute_derivatives_with_multipliers(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        const MatX& H, const MatX& H_dot, const VecX& C_dot) override;

    std::pair<VecX,VecX>get_dL_dx_dL_dxd(
        const VecX& x, const VecX& xd, const VecX& mu,
        const MatX& H)  override;

    VecX compute_multiplier_rhs(
        const VecX& x, const VecX& xd, const VecX& mu) override;

private:
    double k_cons;
    double c_cons;
    int num_obstacles;
    int num_active_frames;
    int total_constraints;
    
    Eigen::Array<Vec3, 1, Eigen::Dynamic> obstacleCenters;
  Eigen::Array<double, 1, Eigen::Dynamic> obstacleRadii;
    
    std::unique_ptr<TanhActivation> activation_ins;
    std::unique_ptr<SphereInequalityConstraint> sphere_ineq_cons;
    
};

#endif