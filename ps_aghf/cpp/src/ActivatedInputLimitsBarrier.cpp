#ifndef ACTIVATED_INPUT_LIMITS_BARRIER_CPP
#define ACTIVATED_INPUT_LIMITS_BARRIER_CPP

#include "ActivatedInputLimitsBarrier.h"
#include "TanhActivation.h"
#include "LowerDifferenceInequalityConstraint.h"
#include "UpperDifferenceInequalityConstraint.h"

ActivatedInputLimitsBarrier::ActivatedInputLimitsBarrier(const VecX& inputLimits_inp,
                                                         const double c_cons_inp,
                                                         const double k_cons_inp) {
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

// ud is not used here...still include?
double ActivatedInputLimitsBarrier::compute_value(const VecX& u, const MatX& ud) {

    if (inputLimits.size() != u.size()) {
        throw std::invalid_argument("u has wrong dimensions or input limits not initialized!");
    }

    if (u.size() != ud.cols()) {
        throw std::invalid_argument("ud must have the same number of columns as u.");
    }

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

MatX ActivatedInputLimitsBarrier::compute_derivative(const VecX& u, const MatX& ud) {

    if (inputLimits.size() != u.size()) {
        throw std::invalid_argument("u has wrong dimensions or input limits not initialized!");
    }

    if (u.size() != ud.cols()) {
        throw std::invalid_argument("ud must have the same number of columns as u.");
    }

    MatX barrier_derivative = MatX::Zero(ud.size());
    VecX dg_dx = VecX::Zeros(u.size());

    double curr_g = 0.0;
    double curr_S = 0.0;
    double dS_dg = 0.0;

    // since q, qd is stacked for each x, won't ud be 2n by n?
    for (int ii = 0; ii < u.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(u(ii), inputLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        dg_dx = ud.col(ii) * ineq_cons_ins->compute_derivative(u(ii), inputLimits(ii));
        dS_dg = activation_ins->compute_derivative(curr_g);

        barrier_derivative.col(ii) = k_cons * (2 * dg_dx * curr_g * curr_S + dg_dx * dS_dg * pow(curr_g, 2));

    }

    return barrier_derivative;

}






#endif // ACTIVATED_INPUT_LIMITS_BARRIER_CPP