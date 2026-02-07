#ifndef ACTIVATED_INPUT_LIMITS_PENALTY_CPP
#define ACTIVATED_INPUT_LIMITS_PENALTY_CPP

#include "ActivatedInputLimitsPenalty.h"

#include "LowerDifferenceInequalityConstraint.h"
#include "TanhActivation.h"
#include "UpperDifferenceInequalityConstraint.h"

ActivatedInputLimitsPenalty::ActivatedInputLimitsPenalty(const Model& model_inp,
                                                         const Data& data_inp,
                                                         const VecX& inputLimits_inp,
                                                         const double c_cons_inp,
                                                         const double k_cons_inp,
                                                         const double scaling_inp) : model(model_inp), data(data_inp), scaling(scaling_inp) {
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

double ActivatedInputLimitsPenalty::compute_value(const VecX& x, const VecX& xd) 
{

    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = (1 / scaling) * xd.tail(model.nv);
    VecX u = pino::rnea(model, data, q, v, a);

    double penalty = 0;
    
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        penalty += k_cons * pow(g, 2) * S_g;

    }

    return penalty;
}


std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX> ActivatedInputLimitsPenalty::compute_derivatives(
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
    VecX a = (1 / scaling) * xd.tail(model.nv);

    MatX du_dq = MatX::Zero(model.nv, model.nv);
    MatX du_dv = MatX::Zero(model.nv, model.nv);
    MatX du_da = MatX::Zero(model.nv, model.nv);

    pino::computeRNEADerivatives(model, data, q, v, a, du_dq, du_dv, du_da);

    VecX u = data.tau;
    MatX du_dx = MatX::Zero(2 * model.nv, model.nv);
    MatX du_dxd = MatX::Zero(2 * model.nv, model.nv);
    MatX d_dt_du_dxd = MatX::Zero(2 * model.nv, model.nv);
    VecX du_dt = VecX::Zero(model.nv);

    du_dx << du_dq.transpose(), du_dv.transpose();
    du_dxd << MatX::Zero(model.nv, model.nv), (1 / scaling) * H;
    d_dt_du_dxd << MatX::Zero(model.nv, model.nv), (1 / scaling) * H_dot;
    du_dt = (1 / scaling) * (H_dot * xd.tail(model.nv) + H * xdd.tail(model.nv)) + C_dot;

    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);

    // iterate through joints, building d_penalty_dx and d_dt_d_penalty_dxd
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        double dS_dg = activation_ins->compute_derivative(g);
        VecX dg_dx = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dx.col(ii);

        double dg_dt = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dt(ii);
        double dS_dt = dg_dt * dS_dg;
        double d_dt_dS_dg = (-1) * c_cons * (1 - pow(tanh(c_cons * g), 2)) * tanh(c_cons * g) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * c_cons * du_dt(ii);
        VecX dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dxd.col(ii);
        VecX d_dt_dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dt_du_dxd.col(ii);

        d_penalty_dx += k_cons * (dg_dx * 2 * g * S_g + dg_dx * dS_dg * pow(g, 2));
        d_dt_d_penalty_dxd += k_cons * ((d_dt_dg_dxd * 2 * g * S_g + dg_dxd * 2 * dg_dt * S_g + dg_dxd * 2 * g * dS_dt) + 
                                 (d_dt_dg_dxd * dS_dg * pow(g, 2) + dg_dxd * d_dt_dS_dg * pow(g, 2) + dg_dxd * dS_dg * 2 * g * dg_dt));
        
    }

    return std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd);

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

    if (H.rows() != model.nv || H.cols() != model.nv) {
        throw std::invalid_argument("H has wrong dimensions.");
    }

    if (H_dot.rows() != model.nv || H_dot.cols() != model.nv) {
        throw std::invalid_argument("H_dot has wrong dimensions.");
    }

    if (C_dot.size() != model.nv) {
        throw std::invalid_argument("C_dot has wrong dimensions.");
    }

    /***** Preparing needed components ******/ 

    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = (1 / scaling) * xd.tail(model.nv);

    MatX du_dq = MatX::Zero(model.nv, model.nv);
    MatX du_dv = MatX::Zero(model.nv, model.nv);
    MatX du_da = MatX::Zero(model.nv, model.nv);

    pino::computeRNEADerivatives(model, data, q, v, a, du_dq, du_dv, du_da);

    // initializing terms

    VecX u = data.tau;
    MatX du_dx = MatX::Zero(2 * model.nv, model.nv);
    MatX du_dxd = MatX::Zero(2 * model.nv, model.nv);
    MatX d_dt_du_dxd = MatX::Zero(2 * model.nv, model.nv);
    VecX du_dt = VecX::Zero(model.nv);
    MatX d_dx_du_dt = MatX::Zero(2 * model.nv, model.nv);
    MatX d_dxd_du_dt = MatX::Zero(2 * model.nv, model.nv);
    MatX d_dxdd_du_dt = MatX::Zero(2 * model.nv, model.nv);

    Eigen::Tensor<double, 3> dHdot_dx(model.nv, model.nv, 2 * model.nv);
    Eigen::Tensor<double, 3> dHdot_dxd(model.nv, model.nv, 2 * model.nv);
    Eigen::Tensor<double, 3> dH_dx(model.nv, model.nv, 2 * model.nv);
    Eigen::Tensor<double, 3> ddu_ddx(2 * model.nv, model.nv, 2 * model.nv);
    Eigen::Tensor<double, 3> d_dxd_du_dx(2 * model.nv, model.nv, 2 * model.nv);
    dHdot_dx.setZero();
    dHdot_dxd.setZero();
    dH_dx.setZero();
    ddu_ddx.setZero();
    d_dxd_du_dx.setZero();

    // filling in terms

    du_dx << du_dq.transpose(), du_dv.transpose(); // why transpose?
    du_dxd << MatX::Zero(model.nv, model.nv), (1 / scaling) * H;
    d_dt_du_dxd << MatX::Zero(model.nv, model.nv), (1 / scaling) * H_dot;
    du_dt = (1 / scaling) * (H_dot * xd.tail(model.nv) + H * xdd.tail(model.nv)) + C_dot;
    d_dxdd_du_dt << MatX::Zero(model.nv, model.nv), (1 / scaling) * H;

    dHdot_dx.slice(
        Eigen::array<Eigen::Index, 3>{0, 0, 0}, 
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = dHdot_dq; // question here, why dHdot_dv = 0?

    dHdot_dxd.slice(
        Eigen::array<Eigen::Index, 3>{0, 0, 0},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = dH_dq;

    dH_dx.slice(
        Eigen::array<Eigen::Index, 3>{0, 0, 0},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = dH_dq;

    Eigen::array<int, 3> shuffle_dims_2_1 = {0, 2, 1};
    Eigen::Tensor<double, 3> ddID_dvdq_ins = ddID_dqdv_ins.shuffle(shuffle_dims_2_1); // question: what is ID?
    Eigen::Tensor<double, 3> ddID_dqda_ins = ddID_dadq_ins.shuffle(shuffle_dims_2_1);

    // put all tensors into regular format
    Eigen::array<int, 3> shuffle_dims_1_0 = {1, 0, 2};
    Eigen::Tensor<double, 3> ddID_ddq = ddID_ddq_ins.shuffle(shuffle_dims_1_0);
    Eigen::Tensor<double, 3> ddID_ddv = ddID_ddv_ins.shuffle(shuffle_dims_1_0);
    Eigen::Tensor<double, 3> ddID_dqdv = ddID_dqdv_ins.shuffle(shuffle_dims_1_0);
    Eigen::Tensor<double, 3> ddID_dvdq = ddID_dvdq_ins.shuffle(shuffle_dims_1_0);
    Eigen::Tensor<double, 3> ddID_dqda = ddID_dqda_ins.shuffle(shuffle_dims_1_0);
    
    ddu_ddx.slice(
        Eigen::array<Eigen::Index, 3>{0, 0, 0},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = ddID_ddq;

    ddu_ddx.slice(
        Eigen::array<Eigen::Index, 3>{0, 0, model.nv},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = ddID_dqdv;

    ddu_ddx.slice(
        Eigen::array<Eigen::Index, 3>{model.nv, 0, 0},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = ddID_dvdq;

    ddu_ddx.slice(
        Eigen::array<Eigen::Index, 3>{model.nv, 0, model.nv},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = ddID_ddv;

    d_dxd_du_dx.slice(
        Eigen::array<Eigen::Index, 3>{0, 0, model.nv},
        Eigen::array<Eigen::Index, 3>{model.nv, model.nv, model.nv}
    ) = ddID_dqda;

    MatX d_dx_du_dt_term_1 = MatX::Zero(model.nv, 2 * model.nv);
    MatX d_dx_du_dt_term_2 = MatX::Zero(model.nv, 2 * model.nv);
    MatX dCdot_dx = MatX::Zero(2 * model.nv, model.nv);
    dCdot_dx << dCdot_dxp1.transpose(), dCdot_dxp2.transpose();
    MatX d_dxd_du_dt_term_1 = MatX::Zero(model.nv, 2 * model.nv);
    MatX dxdp2_dxd = MatX::Zero(model.nv, 2 * model.nv);
    dxdp2_dxd << MatX::Zero(model.nv, model.nv), MatX::Identity(model.nv, model.nv);
    MatX dCdot_dxd = MatX::Zero(2 * model.nv, model.nv);
    dCdot_dxd << dC_dq.transpose(), dC_dv.transpose();

    for (int i = 0; i < 2 * model.nv; i++) {
        Eigen::Tensor<double, 2> dHdot_dx_slice_tensor = dHdot_dx.chip<2>(i);
        MatX dHdot_dx_slice = Eigen::Map<Eigen::MatrixXd>(dHdot_dx_slice_tensor.data(), model.nv, model.nv);
        Eigen::Tensor<double, 2> dH_dx_slice_tensor = dH_dx.chip<2>(i);
        MatX dH_dx_slice = Eigen::Map<Eigen::MatrixXd>(dH_dx_slice_tensor.data(), model.nv, model.nv);

        d_dx_du_dt_term_1.col(i) = dHdot_dx_slice * xd.tail(model.nv);
        d_dx_du_dt_term_2.col(i) = dH_dx_slice * xdd.tail(model.nv);

        Eigen::Tensor<double, 2> dHdot_dxd_slice_tensor = dHdot_dxd.chip<2>(i);
        MatX dHdot_dxd_slice = Eigen::Map<Eigen::MatrixXd>(dHdot_dxd_slice_tensor.data(), model.nv, model.nv);

        d_dxd_du_dt_term_1.col(i) = dHdot_dxd_slice * xd.tail(model.nv) + H_dot * dxdp2_dxd.col(i);

    }

    d_dx_du_dt = (1 / scaling) * (d_dx_du_dt_term_1.transpose() + d_dx_du_dt_term_2.transpose()) + dCdot_dx;
    d_dxd_du_dt = (1 / scaling) * d_dxd_du_dt_term_1.transpose() + dCdot_dxd;

    VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);

    // iterate through joints, building d_penalty_dx and d_dt_d_penalty_dxd
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        double dS_dg = activation_ins->compute_derivative(g);
        VecX dg_dx = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dx.col(ii);

        double dg_dt = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dt(ii);
        double dS_dt = dg_dt * dS_dg;
        double d_dt_dS_dg = (-1) * c_cons * (1 - pow(tanh(c_cons * g), 2)) * tanh(c_cons * g) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * c_cons * du_dt(ii);
        VecX dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dxd.col(ii);
        VecX d_dt_dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dt_du_dxd.col(ii);

        d_penalty_dx += k_cons * (dg_dx * 2 * g * S_g + dg_dx * dS_dg * pow(g, 2));
        d_dt_d_penalty_dxd += k_cons * ((d_dt_dg_dxd * 2 * g * S_g + dg_dxd * 2 * dg_dt * S_g + dg_dxd * 2 * g * dS_dt) + 
                                 (d_dt_dg_dxd * dS_dg * pow(g, 2) + dg_dxd * d_dt_dS_dg * pow(g, 2) + dg_dxd * dS_dg * 2 * g * dg_dt));
        
    }

    MatX jac_term_1_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_2_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_3_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_4_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_5_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_6_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_7_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_8_dx = MatX::Zero(2 * model.nv, 2 * model.nv);

    MatX jac_term_1_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_2_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_3_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_4_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_5_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_6_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_7_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_8_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);

    MatX jac_term_1_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_2_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_3_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_4_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_5_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_6_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_7_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    MatX jac_term_8_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);

    // iterate through joints, building dx, dxd, dxdd jacobians
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        double dS_dg = activation_ins->compute_derivative(g);
        double dg_dt = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dt(ii);
        double ddS_ddg = (-1) * pow(c_cons, 2) * (tanh(c_cons * g) - pow(tanh(c_cons * g), 3));
        double dS_dt = dg_dt * dS_dg;
        double d_dt_dS_dg = (-1) * pow(c_cons, 2) * (1 - pow(tanh(c_cons * g), 2)) * tanh(c_cons * g) * dg_dt;

        VecX dg_dx = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dx.col(ii);
        VecX dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * du_dxd.col(ii);
        VecX d_dt_dg_dxd = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dt_du_dxd.col(ii);
        VecX dS_dx = du_dx.col(ii) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * dS_dg;
        VecX dS_dxd = du_dxd.col(ii) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * dS_dg;
        VecX d_dx_dg_dt = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dx_du_dt.col(ii);
        VecX d_dxd_dg_dt = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dxd_du_dt.col(ii);
        VecX d_dxdd_dg_dt = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dxdd_du_dt.col(ii);
        VecX d_dx_dS_dg = dg_dx * ddS_ddg;
        VecX d_dxd_dS_dg = dg_dxd * ddS_ddg;
        VecX d_dx_dS_dt = d_dx_dg_dt * dS_dg + d_dx_dS_dg * dg_dt;
        VecX d_dxd_dS_dt = d_dxd_dg_dt * dS_dg + d_dxd_dS_dg * dg_dt;
        VecX d_dxdd_dS_dt = d_dxdd_dg_dt * dS_dg;
        VecX d_dx_dt_dS_dg = (2 * pow(c_cons, 3) * dg_dx * (1 - pow(tanh(c_cons * g), 2)) * pow(tanh(c_cons * g), 2) * dg_dt) + 
                             (-1 * pow(c_cons, 3) * dg_dx * pow((1 - pow(tanh(c_cons * g), 2)), 2) * dg_dt) + 
                             (-1 * pow(c_cons, 2) * (1 - pow(tanh(c_cons * g), 2)) * tanh(c_cons * g) * d_dx_dg_dt);

        VecX d_dxd_dt_dS_dg = (2 * pow(c_cons, 3) * dg_dxd * (1 - pow(tanh(c_cons * g), 2)) * pow(tanh(c_cons * g), 2) * dg_dt) + 
                              (-1 * pow(c_cons, 3) * dg_dxd * pow((1 - pow(tanh(c_cons * g), 2)), 2) * dg_dt) + 
                              (-1 * pow(c_cons, 2) * (1 - pow(tanh(c_cons * g), 2)) * tanh(c_cons * g) * d_dxd_dg_dt);

        VecX d_dxdd_dt_dS_dg = (-1 * pow(c_cons, 2) * (1 - pow(tanh(c_cons * g), 2)) * tanh(c_cons * g) * d_dxdd_dg_dt);

        MatX d_dx_dt_dg_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
        MatX d_dx_dt_dg_dxd_upper_part = MatX::Zero(model.nv, 2 * model.nv);
        Eigen::Tensor<double, 2> dHdot_dx_ii_tensor = dHdot_dx.chip<1>(ii);
        MatX d_dx_dt_dg_dxd_lower_part = (1 / scaling) * Eigen::Map<Eigen::MatrixXd>(dHdot_dx_ii_tensor.data(), model.nv, 2 * model.nv);
        d_dx_dt_dg_dxd << d_dx_dt_dg_dxd_upper_part, ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dx_dt_dg_dxd_lower_part;

        MatX d_dxd_dt_dg_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
        MatX d_dxd_dt_dg_dxd_upper_part = MatX::Zero(model.nv, 2 * model.nv);
        Eigen::Tensor<double, 2> dHdot_dxd_ii_tensor = dHdot_dxd.chip<1>(ii);
        MatX d_dxd_dt_dg_dxd_lower_part = (1 / scaling) * Eigen::Map<Eigen::MatrixXd>(dHdot_dxd_ii_tensor.data(), model.nv, 2 * model.nv); // page 12 of note
        d_dxd_dt_dg_dxd << d_dxd_dt_dg_dxd_upper_part, ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dxd_dt_dg_dxd_lower_part;

        MatX d_dx_dg_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
        MatX d_dx_dg_dxd_upper_part = MatX::Zero(model.nv, 2 * model.nv);
        Eigen::Tensor<double, 2> dH_dx_ii_tensor = dH_dx.chip<1>(ii);
        MatX d_dx_dg_dxd_lower_part = (1 / scaling) * Eigen::Map<Eigen::MatrixXd>(dH_dx_ii_tensor.data(), model.nv, 2 * model.nv);
        d_dx_dg_dxd << d_dx_dg_dxd_upper_part, ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dx_dg_dxd_lower_part;

        MatX d_dx_dg_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
        Eigen::Tensor<double, 2> ddu_ddx_ii_tensor = ddu_ddx.chip<1>(ii);
        MatX ddu_ddx_ii = Eigen::Map<Eigen::MatrixXd>(ddu_ddx_ii_tensor.data(), 2 * model.nv, 2 * model.nv);
        d_dx_dg_dx = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * ddu_ddx_ii;

        MatX d_dxd_dg_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
        Eigen::Tensor<double, 2> d_dxd_du_dx_ii_tensor = d_dxd_du_dx.chip<1>(ii);
        MatX d_dxd_du_dx_ii = Eigen::Map<Eigen::MatrixXd>(d_dxd_du_dx_ii_tensor.data(), 2 * model.nv, 2 * model.nv); // question, does this needs scaling?
        d_dxd_dg_dx = ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii)) * d_dxd_du_dx_ii;


        jac_term_1_dx = jac_term_1_dx + ((d_dx_dt_dg_dxd * 2 * g * S_g) + (d_dt_dg_dxd * 2 * dg_dx.transpose() * S_g) + (d_dt_dg_dxd * 2 * g * dS_dx.transpose()));

        jac_term_2_dx = jac_term_2_dx + ((d_dx_dg_dxd * 2 * dg_dt * S_g) + (dg_dxd * 2 * d_dx_dg_dt.transpose() * S_g) + (dg_dxd * 2 * dg_dt * dS_dx.transpose()));

        jac_term_3_dx = jac_term_3_dx + ((d_dx_dg_dxd * 2 * g * dS_dt) + (dg_dxd * 2 * dg_dx.transpose() * dS_dt) + (dg_dxd * 2 * g * d_dx_dS_dt.transpose()));

        jac_term_4_dx = jac_term_4_dx + ((d_dx_dt_dg_dxd * dS_dg * pow(g, 2)) + (d_dt_dg_dxd * d_dx_dS_dg.transpose() * pow(g, 2)) + (d_dt_dg_dxd * dS_dg * 2 * g * dg_dx.transpose()));

        jac_term_5_dx = jac_term_5_dx + ((d_dx_dg_dxd * d_dt_dS_dg * pow(g, 2)) + (dg_dxd * d_dx_dt_dS_dg.transpose() * pow(g, 2)) + (dg_dxd * d_dt_dS_dg * 2 * g * dg_dx.transpose()));

        jac_term_6_dx = jac_term_6_dx + ((d_dx_dg_dxd * dS_dg * 2 * g * dg_dt) + (dg_dxd * d_dx_dS_dg.transpose() * 2 * g * dg_dt) + (dg_dxd * dS_dg * 2 * dg_dx.transpose() * dg_dt) + (dg_dxd * dS_dg * 2 * g * d_dx_dg_dt.transpose()));

        jac_term_7_dx = jac_term_7_dx + ((d_dx_dg_dx * 2 * g * S_g) + (dg_dx * 2 * dg_dx.transpose() * S_g) + (dg_dx * 2 * g * dS_dx.transpose()));

        jac_term_8_dx = jac_term_8_dx + ((d_dx_dg_dx * dS_dg * pow(g, 2)) + (dg_dx * d_dx_dS_dg.transpose() * pow(g, 2)) + (dg_dx * dS_dg * 2 * g * dg_dx.transpose()));


        jac_term_1_dxd = jac_term_1_dxd + ((d_dxd_dt_dg_dxd * 2 * g * S_g) + (d_dt_dg_dxd * 2 * dg_dxd.transpose() * S_g) + (d_dt_dg_dxd * 2 * g * dS_dxd.transpose()));

        jac_term_2_dxd = jac_term_2_dxd + ((dg_dxd * 2 * d_dxd_dg_dt.transpose() * S_g) + (dg_dxd * 2 * dg_dt * dS_dxd.transpose()));

        jac_term_3_dxd = jac_term_3_dxd + ((dg_dxd * 2 * dg_dxd.transpose() * dS_dt) + (dg_dxd * 2 * g * d_dxd_dS_dt.transpose()));

        jac_term_4_dxd = jac_term_4_dxd + ((d_dxd_dt_dg_dxd * dS_dg * pow(g, 2)) + (d_dt_dg_dxd * d_dxd_dS_dg.transpose() * pow(g, 2)) + (d_dt_dg_dxd * dS_dg * 2 * g * dg_dxd.transpose()));

        jac_term_5_dxd = jac_term_5_dxd + ((dg_dxd * d_dxd_dt_dS_dg.transpose() * pow(g, 2)) + (dg_dxd * d_dt_dS_dg * 2 * g * dg_dxd.transpose()));

        jac_term_6_dxd = jac_term_6_dxd + ((dg_dxd * d_dxd_dS_dg.transpose() * 2 * g * dg_dt) + (dg_dxd * dS_dg * 2 * dg_dxd.transpose() * dg_dt) + (dg_dxd * dS_dg * 2 * g * d_dxd_dg_dt.transpose()));

        jac_term_7_dxd = jac_term_7_dxd + ((d_dxd_dg_dx * 2 * g * S_g) + (dg_dx * 2 * dg_dxd.transpose() * S_g) + (dg_dx * 2 * g * dS_dxd.transpose()));

        jac_term_8_dxd = jac_term_8_dxd + ((d_dxd_dg_dx * dS_dg * pow(g, 2)) + (dg_dx * d_dxd_dS_dg.transpose() * pow(g, 2)) + (dg_dx * dS_dg * 2 * g * dg_dxd.transpose()));

        
        jac_term_2_dxdd = jac_term_2_dxdd + (dg_dxd * 2 * d_dxdd_dg_dt.transpose() * S_g);

        jac_term_3_dxdd = jac_term_3_dxdd + (dg_dxd * 2 * g * d_dxdd_dS_dt.transpose());

        jac_term_5_dxdd = jac_term_5_dxdd + (dg_dxd * d_dxdd_dt_dS_dg.transpose() * pow(g, 2));

        jac_term_6_dxdd = jac_term_6_dxdd + (dg_dxd * dS_dg * 2 * g * d_dxdd_dg_dt.transpose());

    }

    MatX d_penalty_contribution_dx = k_cons * ((jac_term_1_dx + jac_term_2_dx + jac_term_3_dx + jac_term_4_dx + jac_term_5_dx + jac_term_6_dx) - (jac_term_7_dx + jac_term_8_dx));
    MatX d_penalty_contribution_dxd = k_cons * ((jac_term_1_dxd + jac_term_2_dxd + jac_term_3_dxd + jac_term_4_dxd + jac_term_5_dxd + jac_term_6_dxd) - (jac_term_7_dxd + jac_term_8_dxd));
    MatX d_penalty_contribution_dxdd = k_cons * ((jac_term_1_dxdd + jac_term_2_dxdd + jac_term_3_dxdd + jac_term_4_dxdd + jac_term_5_dxdd + jac_term_6_dxdd) - (jac_term_7_dxdd + jac_term_8_dxdd));

    return std::make_pair(std::make_pair(d_penalty_dx, d_dt_d_penalty_dxd), std::make_tuple(d_penalty_contribution_dx, d_penalty_contribution_dxd, d_penalty_contribution_dxdd));
    
}


#endif // ACTIVATED_INPUT_LIMITS_PENALTY_CPP