#ifndef ACTIVATED_STATE_LIMITS_BARRIER_CPP
#define ACTIVATED_STATE_LIMITS_BARRIER_CPP

#include "ActivatedStateLimitsBarrier.h"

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

double ActivatedStateLimitsBarrier::compute_value(const VecX& x, const VecX& xd) {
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


std::pair<ActivatedBarrier::VecX, ActivatedBarrier::VecX> ActivatedStateLimitsBarrier::compute_derivative(const VecX& x, 
                                                                                                          const VecX& xd,
                                                                                                          const VecX& xdd,
                                                                                                          const MatX& D,
                                                                                                          const MatX& D_dot,
                                                                                                          const VecX& C_dot) {
    if ( x.size() != stateLimits.size() ) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }

    VecX barrier_derivative = VecX::Zero(x.size());
    double curr_g = 0.0;
    double curr_S = 0.0;
    double dg_dx = 0.0;
    double dS_dg = 0.0;
    for (int ii = 0; ii < x.size(); ii++) {
        curr_g = ineq_cons_ins->compute_value(x(ii), stateLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        dg_dx = ineq_cons_ins->compute_derivative(x(ii), stateLimits(ii));
        dS_dg = activation_ins->compute_derivative(curr_g);
        // Print iteration value, curr_g, curr_S, dg_dx, dS_dg
        // std::cout << "Iteration: " << ii << " curr_g: " << curr_g << " curr_S: " << curr_S << " dg_dx: " << dg_dx << " dS_dg: " << dS_dg << std::endl;

        barrier_derivative(ii) = k_cons * ( curr_g * ( 2.0 * dg_dx * curr_S + curr_g * dS_dg * dg_dx ) );

        // print the value of barrier_derivative(ii) and also the data type
        // std::cout << "barrier_derivative(ii): " << barrier_derivative(ii) << " data type: " << typeid(barrier_derivative(ii)).name() << std::endl;

        // barrier_derivative(ii) = k_cons * ( curr_g * dg_dx * ( 2.0 * curr_S + (c_cons / 2.0) * curr_g * pow( sech( c_cons * curr_g ), 2 ) ) );
    }
    return std::make_pair(VecX::Zero(x.size()), barrier_derivative);
}

std::pair<ActivatedBarrier::VecX, ActivatedBarrier::MatX> ActivatedStateLimitsBarrier::compute_hessian(const VecX& x, const VecX& xd) {
    if ( x.size() != stateLimits.size() ) {
        throw std::invalid_argument("x has wrong row dimensions or state limits not initialized!");
    }

    // std::cout << "Start of the state barrier function" << std::endl;
    // const VecX& q = x.head(2); //HARD CODED FOR DEBUGGING
    // std::cout << "q: " << q << std::endl;

    MatX total_barrier_hessian = MatX::Zero(x.size(), x.size());
    MatX curr_barrier_hessian = MatX::Zero(x.size(), x.size());
    VecX barrier_derivative = VecX::Zero(x.size());
    double curr_g = 0;
    double curr_S = 0;
    double dS_dg = 0;
    double dg_dx_ii = 0.0;
    VecX d__dS_dg__dx = VecX::Zero(x.size());
    VecX dg_dx = VecX::Zero(x.size());
    VecX deriv_term = VecX::Zero(x.size());
    MatX ddg_ddx = MatX::Zero(x.size(), x.size());
    
    // std::cout << "Start of the compute_derivative" << std::endl;
    // print number of frames
    // std::cout << "model.nframes: " << model.nframes << std::endl;

    for (int ii = 0; ii < x.size(); ii++) {
        dg_dx = VecX::Zero(x.size());
        curr_g = ineq_cons_ins->compute_value(x(ii), stateLimits(ii));
        curr_S = activation_ins->compute_value(curr_g);
        dg_dx_ii = ineq_cons_ins->compute_derivative(x(ii), stateLimits(ii));
        dg_dx(ii) = dg_dx_ii;
        dS_dg = activation_ins->compute_derivative(curr_g);
        d__dS_dg__dx = activation_ins->compute_hessian(curr_g) * dg_dx;

        // std::cout << "curr_g: " << curr_g << std::endl;
        // std::cout << "curr_S: " << curr_S << std::endl;
        // std::cout << "dg_dx: " << std::endl;
        // std::cout <<  dg_dx << std::endl;
        // std::cout << "ddg_ddx: " << std::endl;
        // std::cout << ddg_ddx << std::endl;

        // Print iteration value, curr_g, curr_S, dg_dx, dS_dg
        // std::cout << "Iteration: " << ii << " curr_g: " << curr_g << " curr_S: " << curr_S << " dg_dx: " << dg_dx << " dS_dg: " << dS_dg << std::endl;

        barrier_derivative(ii) = k_cons * ( curr_g * ( 2.0 * dg_dx_ii * curr_S + curr_g * dS_dg * dg_dx_ii ) );

        curr_barrier_hessian = k_cons *  ( (2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx) * dg_dx.transpose() +
                                            2 * curr_g * (ddg_ddx * curr_S + dg_dx * (dS_dg * dg_dx).transpose()) + 
                                            curr_g * dS_dg * dg_dx * dg_dx.transpose() +
                                            curr_g * curr_g * (dg_dx * d__dS_dg__dx.transpose() +  dS_dg * ddg_ddx) );

        total_barrier_hessian += curr_barrier_hessian;

        // std::cout << "curr_barrier_hessian: " << std::endl;
        // std::cout << curr_barrier_hessian << std::endl;
         
    }
    // std::cout << "barrier_derivative: " << std::endl;
    // std::cout << barrier_derivative << std::endl;

    return std::make_pair(barrier_derivative, total_barrier_hessian);
    // return total_barrier_hessian;

}

#endif