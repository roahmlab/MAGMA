#ifndef TANH_ACTIVATION_CPP
#define TANH_ACTIVATION_CPP

#include "TanhActivation.h"

TanhActivation::TanhActivation(const double c_inp) : c_constant(c_inp){
}

double TanhActivation::compute_value(const VecX& x) {
    // Add in the future a size check on x
    double activation_value = 0.5 + 0.5 * tanh(c * x);
    return activation_value;
}

VecX TanhActivation::compute_derivative(const VecX& x) {
    // In the future add a size check on x
    VecX activation_derivative = VecX::Zero(x.size());
    activation_derivative = (c / 2.0) * sec(c * x).pow(2);
    return activation_derivative;
}

#endif // TANH_ACTIVATION_CPP