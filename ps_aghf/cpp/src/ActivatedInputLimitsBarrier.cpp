#ifndef ACTIVATED_INPUT_LIMITS_BARRIER_CPP
#define ACTIVATED_INPUT_LIMITS_BARRIER_CPP

#include "ActivatedInputLimitsBarrier.h"

ActivatedInputLimitsBarrier::ActivatedInputLimitsBarrier(const Model& model_inp,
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

double ActivatedInputLimitsBarrier::compute_value(const VecX& x, const VecX& xd) {

    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = x.tail(model.nv);
    VecX u = pino::rnea(model, data, q, v, a);

    double b = 0;
    
    for (int ii = 0; ii < u.size(); ii++) {

        double g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        double S_g = activation_ins->compute_value(g);
        b += k_cons * pow(g, 2) * S_g;

    }

    return b;
}


std::pair<ActivatedBarrier::VecX, ActivatedBarrier::VecX> ActivatedInputLimitsBarrier::compute_derivative(const VecX& x, 
                                                                                                          const VecX& xd,
                                                                                                          const VecX& xdd,
                                                                                                          const MatX& D,
                                                                                                          const MatX& D_dot,
                                                                                                          const VecX& C_dot) {
    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    // form needed components
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = xd.tail(model.nv);

    MatX du_dq = MatX::Zero(x.size() / 2, x.size() / 2);
    MatX du_dv = MatX::Zero(x.size() / 2, x.size() / 2);
    MatX du_da = MatX::Zero(x.size() / 2, x.size() / 2);

    pino::computeRNEADerivatives(model, data, q, v, a, du_dq, du_dv, du_da);

    VecX u = data.tau;
    MatX du_dx = MatX::Zero(x.size(), x.size() / 2); // 4 x 2 for double pendulum
    MatX du_dxd = MatX::Zero(x.size(), x.size() / 2); // 4 x 2 for double pendulum
    MatX d_dt_du_dxd = MatX::Zero(x.size(), x.size() / 2); // 4 x 2 for double pendulum
    VecX du_dt = VecX::Zero(x.size() / 2); // 2 x 1 for double pendulum

    du_dx << du_dq.transpose(), du_dv.transpose();
    du_dxd << MatX::Zero(x.size() / 2, x.size() / 2), D;
    d_dt_du_dxd << MatX::Zero(x.size() / 2, x.size() / 2), D_dot;
    du_dt = D_dot * xd.tail(model.nv) + D * xdd.tail(model.nv) + C_dot;

    VecX db_dx = VecX::Zero(x.size());
    VecX d_dt_db_dxd = VecX::Zero(x.size());

    // iterate through joints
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

        db_dx += k_cons * (dg_dx * 2 * g * S_g + dg_dx * dS_dg * pow(g, 2));
        d_dt_db_dxd += k_cons * ((d_dt_dg_dxd * 2 * g * S_g + dg_dxd * 2 * dg_dt * S_g + dg_dxd * 2 * g * dS_dt) + 
                                 (d_dt_dg_dxd * dS_dg * pow(g, 2) + dg_dxd * d_dt_dS_dg * pow(g, 2) + dg_dxd * dS_dg * 2 * g * dg_dt));
        
    }

    return std::make_pair(db_dx, d_dt_db_dxd);

}

std::pair<ActivatedBarrier::VecX, ActivatedBarrier::MatX> ActivatedInputLimitsBarrier::compute_hessian(const VecX& x, const VecX& xd) {
    // TODO: temp, so compiler doesn't yell
    return std::make_pair(VecX::Zero(x.size()), MatX::Zero(x.size(), x.size()));
}


#endif // ACTIVATED_INPUT_LIMITS_BARRIER_CPP