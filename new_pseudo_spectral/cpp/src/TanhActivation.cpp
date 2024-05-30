#ifndef TANH_ACTIVATION_CPP
#define TANH_ACTIVATION_CPP

#include "TanhActivation.h"

TanhActivation::TanhActivation(const double c_inp) : c_constant(c_inp){
}

double TanhActivation::compute_value(double x) {
    // Add in the future a size check on x
    double activation_value = 0.5 + 0.5 * tanh(c_constant * x);
    return activation_value;
}

double TanhActivation::compute_derivative(double x) {
    // In the future add a size check on x
    // VecX activation_derivative = VecX::Zero(x.size());
    // double activation_derivative = (c_constant / 2.0) * pow((1.0 / cos(c_constant * x)), 2);


    double activation_derivative = (c_constant / 2.0) * (1 - pow(tanh(c_constant * x), 2));
    return activation_derivative;
}

// S_i = @(g) 0.5*(1 + tanh(k_step * g));
// dS_i_dx = @(g,dg_dx) 0.5*k_step*dg_dx*(sech(k_step*g))^2;
// dS_i_dg = @(g) 0.5*k_step*(sech(k_step*g))^2;

// d__dS_i_dg__dx = @(g,dg_dx) -k_step^2 * (sech(k_step*g))^2 * tanh(k_step * g) * dg_dx;

double TanhActivation::compute_hessian(double x) {
    // In the future add a size check on x
    // VecX activation_derivative = VecX::Zero(x.size());
    // double activation_derivative = (c_constant / 2.0) * pow((1.0 / cos(c_constant * x)), 2);


    double activation_hessian = -pow(c_constant, 2) * (1 - pow(tanh(c_constant * x), 2)) * tanh(c_constant * x);
    return activation_hessian;
}

#endif // TANH_ACTIVATION_CPP