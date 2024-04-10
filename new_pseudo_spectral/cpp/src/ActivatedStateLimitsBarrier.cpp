#ifndef ACTIVATED_STATE_LIMITS_BARRIER_CPP
#define ACTIVATED_STATE_LIMITS_BARRIER_CPP

#include <cmath>

#include "ActivatedStateLimitsBarrier.h"
#include "TanhActivation.h"
#include "DifferenceInequalityConstraint.h"

ActivatedStateLimitsBarrier::ActivatedStateLimitsBarrier(const VecX& stateLimitsLower_inp, 
                                                         const VecX& stateLimitsUpper_inp, 
                                                         const double c_cons_inp,
                                                         const double k_cons_inp) {
    stateLimitsLower = stateLimitsLower_inp;
    stateLimitsUpper = stateLimitsUpper_inp;
    c_cons = c_cons_inp;
    k_cons = k_cons_inp;
    activation_ins = TanhActivation(c_cons_inp);
    ineq_cons_ins = DifferenceInequalityConstraint();
}

double ActivatedStateLimitsBarrier::compute_value(const VecX& x) {
    if (x.size() != stateLimitsLower.size() || x.size() != stateLimitsUpper.size()) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }
    double total_barrier_value = 0;
    double curr_g = 0;
    double curr_S = 0;
    for (int ii = 0; ii < x.size(); ii++) {
        curr_g = pow(ineq_cons_ins.compute_value(x(ii), stateLimitsLower(i), stateLimitsUpper(i)), 2);
        curr_S = activation_ins.compute_value(x(ii));
        total_barrier_value += k_cons * curr_g * curr_S;
    }
    return total_barrier_value;
}

VecX ActivatedStateLimitsBarrier::compute_derivative(const VecX& x) {
    if (x.size() != stateLimitsLower.size() || 
        x.size() != stateLimitsUpper.size()) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }

    VecX barrier_derivative = VecX::Zero(x.size());
    for (int ii = 0; ii < s.size(); ii++) {
        
    }
}

#endif