#ifndef ACTIVATED_STATE_LIMITS_BARRIER_CPP
#define ACTIVATED_STATE_LIMITS_BARRIER_CPP



#include "ActivatedStateLimitsBarrier.h"
#include "TanhActivation.h"
#include "LowerDifferenceInequalityConstraint.h"
#include "UpperDifferenceInequalityConstraint.h"

ActivatedStateLimitsBarrier::ActivatedStateLimitsBarrier(const VecX& stateLimits_inp,
                                                         const double c_cons_inp,
                                                         const double k_cons_inp) {
    stateLimits = stateLimits_inp;
    c_cons = c_cons_inp;
    k_cons = k_cons_inp;
    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);

    if ( stateLimits(0) < 0 ) {
        ineq_cons_ins = std::make_unique<LowerDifferenceInequalityConstraint>();
    }
    else {
        ineq_cons_ins = std::make_unique<UpperDifferenceInequalityConstraint>();
    }
}

double ActivatedStateLimitsBarrier::compute_value(const VecX& x) {
    if ( x.size() != stateLimits.size() ) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }
    double total_barrier_value = 0;
    double curr_g = 0;
    double curr_S = 0;
    for (int ii = 0; ii < x.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(x(ii), stateLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        total_barrier_value += k_cons * pow(curr_g, 2) * curr_S;
    }
    return total_barrier_value;
}

// VecX
Eigen::VectorXd ActivatedStateLimitsBarrier::compute_derivative(const VecX& x) {
    if ( x.size() != stateLimits.size() ) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }

    VecX barrier_derivative = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dg_dx = 0;
    double dS_dg = 0;
    for (int ii = 0; ii < x.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(x(ii), stateLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        dg_dx = ineq_cons_ins->compute_derivative(x(ii), stateLimits(ii));
        dS_dg = activation_ins->compute_derivative(curr_g);
        barrier_derivative(ii) = k_cons * ( curr_g * ( 2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) );
        // barrier_derivative(ii) = k_cons * ( curr_g * dg_dx * ( 2.0 * curr_S + (c_cons / 2.0) * curr_g * pow( sech( c_cons * curr_g ), 2 ) ) );
    }
    return barrier_derivative;
}

#endif