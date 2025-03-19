#ifndef ACTIVATED_ENDPOINT_PENALTY_H
#define ACTIVATED_ENDPOINT_PENALTY_H

#include <Eigen/Dense>
#include <unsupported/Eigen/CXX11/Tensor>
#include <iostream>

#include "InequalityConstraint.h"

// Base class for an endpoint penalty function that utilizes an activation function
// Mathematically, the penalty looks like k_cons * g_i(X_s)^2 * S( g_i(X_s) )
class ActivatedPenalty
{
 public:
  using Vec3 = Eigen::Vector3d;
  using VecX = Eigen::VectorXd;
  using MatX = Eigen::MatrixXd;

  ActivatedPenalty() = default;

  ~ActivatedPenalty() = default;

  virtual double compute_value(const VecX& x, const VecX& xd) = 0;

  virtual std::pair<VecX, VecX> compute_derivatives(const VecX& x,
                                                    const VecX& xd,
                                                    const VecX& xdd, 
                                                    const MatX& H, 
                                                    const MatX& H_dot, 
                                                    const VecX& C_dot) = 0;

  virtual std::pair<std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX>, std::tuple<ActivatedPenalty::MatX, ActivatedPenalty::MatX, ActivatedPenalty::MatX>> compute_hessian(
    const VecX& x, const VecX& xd, const VecX& xdd, const MatX& H, const MatX& H_dot, const VecX& C_dot,
    const Eigen::Tensor<double, 3>& dHdot_dq, const Eigen::Tensor<double, 3>& dH_dq, const MatX& dCdot_dxp1, const MatX& dCdot_dxp2,
    const Eigen::Tensor<double, 3>& ddID_ddq_ins, const Eigen::Tensor<double, 3>& ddID_ddv_ins, const Eigen::Tensor<double, 3>& ddID_dqdv_ins, const Eigen::Tensor<double, 3>& ddID_dadq_ins,
    const MatX& dC_dq, const MatX& dC_dv) = 0;

  // private:
  //     Activation activation_ins;
  //     InequalityConstraint ineq_cons_ins;
};

#endif  // ACTIVATED_ENDPOINT_PENALTY_H
