  #ifndef ACTIVATED_STATE_LIMITS_PENALTY_CPP
  #define ACTIVATED_STATE_LIMITS_PENALTY_CPP

  #include "ActivatedStateLimitsPenalty.h"

  #include "LowerDifferenceInequalityConstraint.h"
  #include "TanhActivation.h"
  #include "UpperDifferenceInequalityConstraint.h"

  ActivatedStateLimitsPenalty::ActivatedStateLimitsPenalty(
      const VecX& stateLimits_inp,
      const double c_cons_inp,
      const double k_cons_inp)
  {
    stateLimits = stateLimits_inp;
    c_cons = c_cons_inp;
    k_cons = k_cons_inp;
    activation_ins = std::make_unique<TanhActivation>(c_cons_inp);

    if (stateLimits(0) < 0)
    {
      ineq_cons_ins = std::make_unique<LowerDifferenceInequalityConstraint>();
    }
    else
    {
      ineq_cons_ins = std::make_unique<UpperDifferenceInequalityConstraint>();
    }
  }

  double ActivatedStateLimitsPenalty::compute_value(const VecX& x, const VecX& xd)
  {
    if (x.size() != stateLimits.size())
    {
      throw std::invalid_argument(
          "x has wrong row dimensions or state limits not initialized!");
    }
    double total_penalty_value = 0;
    double curr_g = 0;
    double curr_S = 0;
    for (int ii = 0; ii < x.size(); ii++)
    {
      curr_g = ineq_cons_ins->compute_value(x(ii), stateLimits(ii));
      curr_S = activation_ins->compute_value(curr_g);
      total_penalty_value += k_cons * pow(curr_g, 2) * curr_S;
    }
    return total_penalty_value;
  }

  // VecX
  std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX> ActivatedStateLimitsPenalty::compute_derivatives(
    const VecX& x, const VecX& xd, const VecX& xdd, const MatX& D, const MatX& D_dot, const VecX& C_dot)
  {
    if (x.size() != stateLimits.size())
    {
      throw std::invalid_argument(
          "x has wrong row dimensions or state limits not initialized!");
    }

    VecX penalty_derivative = VecX::Zero(x.size());
    double curr_g = 0.0;
    double curr_S = 0.0;
    double dg_dx = 0.0;
    double dS_dg = 0.0;
    for (int ii = 0; ii < x.size(); ii++)
    {
      curr_g = ineq_cons_ins->compute_value(x(ii), stateLimits(ii));
      curr_S = activation_ins->compute_value(curr_g);
      dg_dx = ineq_cons_ins->compute_derivative(x(ii), stateLimits(ii));
      dS_dg = activation_ins->compute_derivative(curr_g);
      // Print iteration value, curr_g, curr_S, dg_dx, dS_dg
      // std::cout << "Iteration: " << ii << " curr_g: " << curr_g << " curr_S: "
      // << curr_S << " dg_dx: " << dg_dx << " dS_dg: " << dS_dg << std::endl;

      penalty_derivative(ii) =
          k_cons * (curr_g * (2.0 * dg_dx * curr_S + curr_g * dS_dg * dg_dx));

      // print the value of penalty_derivative(ii) and also the data type
      // std::cout << "penalty_derivative(ii): " << penalty_derivative(ii) << "
      // data type: " << typeid(penalty_derivative(ii)).name() << std::endl;

      // penalty_derivative(ii) = k_cons * ( curr_g * dg_dx * ( 2.0 * curr_S +
      // (c_cons / 2.0) * curr_g * pow( sech( c_cons * curr_g ), 2 ) ) );
    }
    return std::make_pair(penalty_derivative, VecX::Zero(x.size()));
  }

std::pair<std::pair<ActivatedPenalty::VecX, ActivatedPenalty::VecX>, std::tuple<ActivatedPenalty::MatX, ActivatedPenalty::MatX, ActivatedPenalty::MatX>> ActivatedStateLimitsPenalty::compute_hessian(
    const VecX& x, const VecX& xd, const VecX& xdd, const MatX& H, const MatX& H_dot, const VecX& C_dot,
    const Eigen::Tensor<double, 3>& dHdot_dq, const Eigen::Tensor<double, 3>& dH_dq, const MatX& dCdot_dxp1, const MatX& dCdot_dxp2,
    const Eigen::Tensor<double, 3>& ddID_ddq_ins, const Eigen::Tensor<double, 3>& ddID_ddv_ins, const Eigen::Tensor<double, 3>& ddID_dqdv_ins, const Eigen::Tensor<double, 3>& ddID_dadq_ins,
    const MatX& dC_dq, const MatX& dC_dv)
{
  if (x.size() != stateLimits.size())
  {
    throw std::invalid_argument(
        "x has wrong row dimensions or state limits not initialized!");
  }

  // std::cout << "Start of the state penalty function" << std::endl;
  // const VecX& q = x.head(2); //HARD CODED FOR DEBUGGING
  // std::cout << "q: " << q << std::endl;

  MatX total_penalty_hessian = MatX::Zero(x.size(), x.size());
  MatX curr_penalty_hessian = MatX::Zero(x.size(), x.size());
  VecX penalty_derivative = VecX::Zero(x.size());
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

  for (int ii = 0; ii < x.size(); ii++)
  {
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
    // std::cout << "Iteration: " << ii << " curr_g: " << curr_g << " curr_S: "
    // << curr_S << " dg_dx: " << dg_dx << " dS_dg: " << dS_dg << std::endl;

    penalty_derivative(ii) =
        k_cons *
        (curr_g * (2.0 * dg_dx_ii * curr_S + curr_g * dS_dg * dg_dx_ii));

    curr_penalty_hessian =
        k_cons *
        ((2 * dg_dx * curr_S + curr_g * dS_dg * dg_dx) * dg_dx.transpose() +
         2 * curr_g * (ddg_ddx * curr_S + dg_dx * (dS_dg * dg_dx).transpose()) +
         curr_g * dS_dg * dg_dx * dg_dx.transpose() +
         curr_g * curr_g *
             (dg_dx * d__dS_dg__dx.transpose() + dS_dg * ddg_ddx));

    total_penalty_hessian += curr_penalty_hessian;

    // std::cout << "curr_penalty_hessian: " << std::endl;
    // std::cout << curr_penalty_hessian << std::endl;
  }
  // std::cout << "penalty_derivative: " << std::endl;
  // std::cout << penalty_derivative << std::endl;

  return std::make_pair(std::make_pair(penalty_derivative, VecX::Zero(x.size())), std::make_tuple(MatX::Zero(x.size(), x.size()) - total_penalty_hessian, MatX::Zero(x.size(), x.size()), MatX::Zero(x.size(), x.size())));
  // return total_penalty_hessian;
}

#endif