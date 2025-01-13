#ifndef ACTIVATED_INPUT_LIMITS_ENDPOINT_PENALTY_CPP
#define ACTIVATED_INPUT_LIMITS_ENDPOINT_PENALTY_CPP

#include "ActivatedInputLimitsEndpointPenalty.h"

#include "LowerDifferenceInequalityConstraint.h"
#include "TanhActivation.h"
#include "UpperDifferenceInequalityConstraint.h"

ActivatedInputLimitsEndpointPenalty::ActivatedInputLimitsEndpointPenalty(const Model& model_inp,
                                                                         const Data& data_inp,
                                                                         const VecX& inputLimits_inp,
                                                                         const double c_cons_inp,
                                                                         const double k_cons_inp) : model(model_inp), data(data_inp) {
    inputLimits = inputLimits_inp;
    c_cons = c_cons_inp;
    k_cons = k_cons_inp;
    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);

    if (inputLimits(0) < 0) {
        ineq_cons_ins = std::make_unique<LowerDifferenceInequalityConstraint>();
    }
    else {
        ineq_cons_ins = std::make_unique<UpperDifferenceInequalityConstraint>();
    }
}

// TODO: first and last set of x, xd can be obtained from cheb.py, should maybe define a new function in cheb to get them
// then modify the parameters of compute_PSAGHF_jac to include x0 and xf

double ActivatedInputLimitsEndpointPenalty::compute_value(const VecX& x, const VecX& xd) 
{

    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);
    VecX u = pino::rnea(model, data, q, v, a);

    double penalty = 0;
    
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        penalty += k_cons * pow(g, 2) * S_g;

    }

    return penalty;
}

std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX> ActivatedInputLimitsEndpointPenalty::compute_derivatives(
    const VecX& x, const VecX& xd, const VecX& xdd, const MatX& H, const MatX& H_dot, const VecX& C_dot) 
{
    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    if (x.size() != xdd.size()) {
        throw std::invalid_argument("xdd must have the same number of columns as x.");
    }

    if (H.rows() != x.size() / 2 || H.cols() != x.size() / 2) {
        throw std::invalid_argument("H has wrong dimensions.");
    }

    if (H_dot.rows() != x.size() / 2 || H_dot.cols() != x.size() / 2) {
        throw std::invalid_argument("H_dot has wrong dimensions.");
    }

    if (C_dot.size() != x.size() / 2) {
        throw std::invalid_argument("C_dot has wrong dimensions.");
    }

    // form needed components
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);
    VecX u = pino::rnea(model, data, q, v, a);

    MatX du_dxd = MatX::Zero(2 * model.nv, model.nv);
    du_dxd << MatX::Zero(model.nv, model.nv), H;

    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);

    // iterate through joints
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        double dS_dg = activation_ins->compute_derivative(g);
        VecX dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dxd.col(ii);

        d_penalty_dxd += k_cons * (dg_dxd * 2 * g * S_g + dg_dxd * dS_dg * pow(g, 2));
        
    }

    return std::make_pair(d_penalty_dxd, VecX::Zero(2 * model.nv));

}

std::pair<std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX>, std::tuple<ActivatedPenalty::MatX, ActivatedPenalty::MatX, ActivatedPenalty::MatX>> ActivatedInputLimitsPenalty::compute_hessian(
    const VecX& x, const VecX& xd, const VecX& xdd, const MatX& H, const MatX& H_dot, const VecX& C_dot,
    const Eigen::Tensor<double, 3>& dHdot_dq, const Eigen::Tensor<double, 3>& dH_dq, const MatX& dCdot_dxp1, const MatX& dCdot_dxp2,
    const Eigen::Tensor<double, 3>& ddID_ddq_ins, const Eigen::Tensor<double, 3>& ddID_ddv_ins, const Eigen::Tensor<double, 3>& ddID_dqdv_ins, const Eigen::Tensor<double, 3>& ddID_dadq_ins,
    const MatX& dC_dq, const MatX& dC_dv) {

    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    if (x.size() != xdd.size()) {
        throw std::invalid_argument("xdd must have the same number of columns as x.");
    }

    if (H.rows() != x.size() / 2 || H.cols() != x.size() / 2) {
        throw std::invalid_argument("H has wrong dimensions.");
    }

    if (H_dot.rows() != x.size() / 2 || H_dot.cols() != x.size() / 2) {
        throw std::invalid_argument("H_dot has wrong dimensions.");
    }

    if (C_dot.size() != x.size() / 2) {
        throw std::invalid_argument("C_dot has wrong dimensions.");
    }

    // form needed components
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);
    VecX u = pino::rnea(model, data, q, v, a);

    MatX du_dxd = MatX::Zero(2 * model.nv, model.nv);
    du_dxd << MatX::Zero(model.nv, model.nv), H;

    VecX d_penalty_dxd = VecX::Zero(2 * model.nv);
    MatX d_dxd_d_penalty_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);

    // iterate through joints, building d_penalty_dxd and d_dxd_d_penalty_dxd
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        double dS_dg = activation_ins->compute_derivative(g);
        double ddS_ddg = (-1) * pow(c_cons, 2) * (tanh(c_cons * g) - pow(tanh(c_cons * g), 3));
        VecX dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dxd.col(ii);
        VecX dS_dxd = du_dxd.col(ii) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * dS_dg;
        VecX d_dxd_dS_dg = dg_dxd * ddS_ddg;

        d_penalty_dxd += k_cons * (dg_dxd * 2 * g * S_g + dg_dxd * dS_dg * pow(g, 2));

        d_dxd_d_penalty_dxd += k_cons * ((dg_dxd * 2 * dg_dxd.transpose() * S_g) + 
                                         (dg_dxd * 2 * g * dS_dxd.transpose()) + 
                                         (dg_dxd * d_dxd_dS_dg.transpose() * pow(g, 2)) + 
                                         (dg_dxd * dS_dg * 2 * g * dg_dxd.transpose()));
        
    }

    return std::make_pair(std::make_pair(d_penalty_dxd, VecX::Zero(2 * model.nv)), std::make_tuple(d_dxd_d_penalty_dxd, MatX::Zero(2 * model.nv, 2 * model.nv), MatX::Zero(2 * model.nv, 2 * model.nv)));
}

#endif // ACTIVATED_INPUT_LIMITS_ENDPOINT_PENALTY_CPP