#ifndef ACTIVATED_INPUT_LIMITS_PENALTY_H
#define ACTIVATED_INPUT_LIMITS_PENALTY_H

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <tuple>

#include "ActivatedPenalty.h"
#include "Activation.h"
#include "StateInequalityConstraint.h"
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>

namespace pino = pinocchio;

class ActivatedInputLimitsPenalty : public ActivatedPenalty {

public:

    using Model = pino::Model;
    using Data = pino::Data;

    ActivatedInputLimitsPenalty() = default;
    
    ActivatedInputLimitsPenalty(const Model& model_inp,
                                const Data& data_inp,
                                const VecX& inputLimits_inp,
                                const double c_cons_inp,
                                const double k_cons_inp,
                                const double scaling_inp);

    ~ActivatedInputLimitsPenalty() = default;

    double compute_value(const VecX& x, const VecX& xd) override;

    std::pair<VecX, VecX> compute_derivatives(const VecX& x, 
                                              const VecX& xd,
                                              const VecX& xdd,
                                              const MatX& H,
                                              const MatX& H_dot,
                                              const VecX& C_dot) override;
                                             
    std::pair<std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX>, std::tuple<ActivatedPenalty::MatX, ActivatedPenalty::MatX, ActivatedPenalty::MatX>> compute_hessian(
        const VecX& x, const VecX& xd, const VecX& xdd, const MatX& H, const MatX& H_dot, const VecX& C_dot,
        const Eigen::Tensor<double, 3>& dHdot_dq, const Eigen::Tensor<double, 3>& dH_dq, const MatX& dCdot_dxp1, const MatX& dCdot_dxp2,
        const Eigen::Tensor<double, 3>& ddID_ddq_ins, const Eigen::Tensor<double, 3>& ddID_ddv_ins, const Eigen::Tensor<double, 3>& ddID_dqdv_ins, const Eigen::Tensor<double, 3>& ddID_dadq_ins,
        const MatX& dC_dq, const MatX& dC_dv) override;

    Model model;
    Data data;

    VecX inputLimits;
    double c_cons;
    double k_cons;
    double scaling;

private:

    std::unique_ptr<StateInequalityConstraint> ineq_cons_ins;
    std::unique_ptr<Activation> activation_ins;

};

#endif // ACTIVATED_INPUT_LIMITS_PENALTY_H