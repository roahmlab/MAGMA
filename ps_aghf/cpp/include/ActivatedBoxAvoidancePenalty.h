// Heavily based on RAPTOR: https://github.com/roahmlab/RAPTOR

#ifndef ACTIVATED_BOX_AVOIDANCE_PENALTY
#define ACTIVATED_BOX_AVOIDANCE_PENALTY

#include <memory>
#include <unsupported/Eigen/CXX11/Tensor>
#include <unsupported/Eigen/KroneckerProduct>

#include "ActivatedPenalty.h"
#include "BoxInequalityConstraint.h"
#include "TanhActivation.h"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"

namespace pino = pinocchio;


class ActivatedBoxAvoidancePenalty : public ActivatedPenalty
{
public:
    using Model = pino::Model;
    using Data = pino::Data;
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;
    using Mat3 = Eigen::Matrix3d;

    ActivatedBoxAvoidancePenalty() = default;
    ActivatedBoxAvoidancePenalty(const Model& model_inp,
                                  const Data& data_inp,
                                  const double k_cons_inp,
                                  const double c_cons_inp,
                                  const std::vector<Vec3>& boxCenters_input,
                                  const std::vector<Vec3>& boxOrientation_input,
                                  const std::vector<Vec3>& boxSize_input,
                                  const std::vector<double>& jointsSphereRadius_input
                                  );

    // Destructor
    ~ActivatedBoxAvoidancePenalty() = default;

    // class methods
    double compute_value(const VecX& x, const VecX& xd) override;

    std::pair<VecX, VecX> compute_derivatives(const VecX& x, 
                                            const VecX& xd,
                                            const VecX& xdd,
                                            const MatX& D,
                                            const MatX& D_dot,
                                            const VecX& C_dot) override;

    std::pair<
        std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX>, 
        std::tuple<ActivatedPenalty::MatX, ActivatedPenalty::MatX, ActivatedPenalty::MatX> > compute_hessian(
            const VecX& x, 
            const VecX& xd, 
            const VecX& xdd, 
            const MatX& H,
            const MatX& H_dot,
            const VecX& C_dot,
            const Eigen::Tensor<double, 3>& dHdot_dq,
            const Eigen::Tensor<double, 3>& dH_dq,
            const MatX& dCdot_dxp1,
            const MatX& dCdot_dxp2,
            const Eigen::Tensor<double, 3>& ddID_ddq_ins,
            const Eigen::Tensor<double, 3>& ddID_ddv_ins,
            const Eigen::Tensor<double, 3>& ddID_dqdv_ins,
            const Eigen::Tensor<double, 3>& ddID_dadq_ins,
            const MatX& dC_dq, const MatX& dC_dv) override; // return both jacobian and hessian

    // Class members
    Model model;
    Data data;
    std::unique_ptr<BoxInequalityConstraint> box_ineq_cons;
    std::unique_ptr<Activation> activation_ins;

    double c_cons;
    double k_cons;
    int num_obstacles = 0;
    std::vector<Vec3> boxCenters;
    std::vector<Vec3> boxOrientation;
    std::vector<Vec3> boxSize;
    std::vector<double> jointsSphereRadius;
    Eigen::Array<Mat3, 1, Eigen::Dynamic> boxR;

};

#endif // ACTIVATED_BOX_AVOIDANCE_PENALTY
