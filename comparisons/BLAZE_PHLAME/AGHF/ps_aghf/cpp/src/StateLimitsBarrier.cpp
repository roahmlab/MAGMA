#ifndef STATE_LIMITS_BARRIER_CPP
#define STATE_LIMITS_BARRIER_CPP

#include "StateLimitsBarrier.h"

StateLimitsBarrier::StateLimitsBarrier(const VecX& stateLimitsLower_inp, 
                                       const VecX& stateLimitsUpper_inp, 
                                       const double tau_inp) :
    stateLimitsLower(stateLimitsLower_inp),
    stateLimitsUpper(stateLimitsUpper_inp),
    Barriers(tau_inp) {
}

double StateLimitsBarrier::compute_value(const VecX& x) {
    if (x.size() != stateLimitsLower.size() || x.size() != stateLimitsUpper.size()) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }

    double total_barrier_value = 0;
    for (int i = 0; i < x.size(); i++) {
        total_barrier_value += exp(-(stateLimitsUpper(i) - x(i)) / tau) + 
                               exp(-(x(i) - stateLimitsLower(i)) / tau);
    }
    
    return total_barrier_value;
}

Eigen::VectorXd StateLimitsBarrier::compute_derivative(const VecX& x) {
    if (x.size() != stateLimitsLower.size() || 
        x.size() != stateLimitsUpper.size()) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }

    VecX barrier_derivative = VecX::Zero(x.size());
    for (int i = 0; i < x.size(); i++) {
        barrier_derivative(i) = (1 / tau) * (exp(-(stateLimitsUpper(i) - x(i)) / tau) - 
                                             exp(-(x(i) - stateLimitsLower(i)) / tau));
    }

    return barrier_derivative;
}

#endif // STATE_LIMITS_BARRIER_CPP