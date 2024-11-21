#ifndef ACTIVATED_INPUT_LIMITS_BARRIER_CPP
#define ACTIVATED_INPUT_LIMITS_BARRIER_CPP

#include "ActivatedInputLimitsBarrier.h"

// TODO: do we need to add non-activated inputLimitsBarrier class?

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

    VecX u = VecX::Zero(x.size() / 2);

    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = x.tail(model.nv);

    u = pino::rnea(model, data, q, v, a);

    double total_barrier_value = 0;
    double curr_g = 0;
    double curr_S = 0;

    for (int ii = 0; ii < u.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        total_barrier_value += k_cons + pow(curr_g, 2) + curr_S;
    }

    return total_barrier_value;
}


ActivatedBarrier::VecX ActivatedInputLimitsBarrier::compute_derivative(const VecX& x, const VecX& xd) {

    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    // form needed components
    MatX du_dx = MatX::Zero(x.size(), x.size() / 2);
    
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = x.tail(model.nv);

    MatX du_dq = MatX::Zero(x.size() / 2, x.size() / 2);
    MatX du_dv = MatX::Zero(x.size() / 2, x.size() / 2);
    MatX du_da = MatX::Zero(x.size() / 2, x.size() / 2);

    pino::computeRNEADerivatives(model, data, q, v, a, du_dq, du_dv, du_da);

    VecX u = data.tau;
    du_dx << du_dq, du_dv;

    double curr_g = 0.0;
    double curr_S = 0.0;
    double dS_dg = 0.0;

    VecX db_dx = VecX::Zero(x.size());
    VecX dg_dx = VecX::Zero(x.size());

    for (int ii = 0; ii < u.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        dg_dx = du_dx.col(ii) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii));
        dS_dg = activation_ins->compute_derivative(curr_g);

        db_dx += k_cons * (dg_dx * 2 * curr_g * curr_S + dg_dx * dS_dg * pow(curr_g, 2));
    }

    return db_dx;

}

std::pair<ActivatedBarrier::VecX, ActivatedBarrier::MatX> ActivatedInputLimitsBarrier::compute_hessian(const VecX& x, const VecX& xd) {
    // TODO: temp, so compiler doesn't yell
    return std::make_pair(VecX::Zero(x.size()), MatX::Zero(x.size(), x.size()));
}

// TODO: only input constraints have such a derivative, how to integrate into common interface?
ActivatedBarrier::VecX ActivatedInputLimitsBarrier::compute_db_dxd(const VecX& x, const VecX& xd) {

    if (inputLimits.size() != x.size() / 2) {
        throw std::invalid_argument("x has wrong dimensions or input limits not initialized!");
    }

    if (x.size() != xd.size()) {
        throw std::invalid_argument("xd must have the same number of columns as x.");
    }

    // form needed components
    MatX du_dxd = MatX::Zero(x.size(), x.size() / 2);
    du_dxd << MatX::Zero(data.D.size(), data.D.size()), data.D.asDiagonal(); // TODO: not sure this D is the H matrix
    
    VecX q = x.head(model.nv);
    VecX v = x.tail(model.nv);
    VecX a = x.tail(model.nv);

    VecX u = pino::rnea(model, data, q, v, a);

    double curr_g = 0.0;
    double curr_S = 0.0;
    double dS_dg = 0.0;

    VecX db_dxd = VecX::Zero(x.size());
    VecX dg_dxd = VecX::Zero(x.size());
    
    // iterate through joints
    for (int ii = 0; ii < u.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        dg_dxd = du_dxd.col(ii) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii));
        dS_dg = activation_ins->compute_derivative(curr_g);

        db_dxd += k_cons * (dg_dxd * 2 * curr_g * curr_S + dg_dxd * dS_dg * pow(curr_g, 2));
    }

    return db_dxd;
}



#endif // ACTIVATED_INPUT_LIMITS_BARRIER_CPP