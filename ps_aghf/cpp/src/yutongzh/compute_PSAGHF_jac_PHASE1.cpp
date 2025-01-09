void AghfPybindWrapper::compute_PSAGHF_jac_PHASE1(const Eigen::Ref<MatX> x,
                                           const Eigen::Ref<MatX> xd,
                                           const Eigen::Ref<MatX> xdd,
                                           const int num_samples,
                                           Eigen::Ref<MatX> AGHF_jac)
{
  // Corresponds to the formulation where the lagrangian is augmented by
  // multiplying it by a penalty function

  // std::cout << "inside jacobian function" << std::endl;
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  // std::cout << "past first check" << std::endl;
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  // std::cout << "past 2nd check" << std::endl;
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  // std::cout << "past 3rd check" << std::endl;
  if (AGHF_jac.rows() != 2 * model.nv * num_ps_nodes ||
      AGHF_jac.cols() != 2 * model.nv * num_ps_nodes)
  {
    throw std::invalid_argument("AGHF jacobian has wrong dimensions!");
  }

  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each ps nodes
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);

    // Compute dOmega_dx

    dOmega_dxp2.block(model.nv, 0, model.nv, model.nv) = - 2 * pow(scaling, 2) * k_diag;

    // Compute dOmega_dxd
    dOmega_dxdp1.block(model.nv, 0, model.nv, model.nv) = 2 * scaling * k_diag;  // from dOmega1_dxdp1 

    dOmega_dxdp2.block(0, 0, model.nv, model.nv) = - 2 * scaling * k_diag;

    // Compute dOmega_dxdd

    dOmega_dxddp1.block(0, 0, model.nv, model.nv) = 2 * k_diag;

    // Reset everything back to 0
    double penalty_val = 0;
    d_penalty_dx.setZero();
    d_dt_d_penalty_dxd.setZero();
    d_penalty_contribution_dx.setZero();
    d_penalty_contribution_dxd.setZero();
    d_penalty_contribution_dxdd.setZero();

    // compute ID second order derivatives again but with xdp2 only for input constraints
    if (recompute_ID_2D) {

      ddID_ddq.setZero();
      ddID_ddv.setZero();
      ddID_dqdv.setZero();
      ddID_dadq.setZero();

      pino::ComputeRNEASecondOrderDerivatives(model, data, xp1, xp2, xdp2, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq);
    }

    // compute penalties
    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      // std::cout << "x: " << x.row(i) << std::endl;
      double penalty_val_i =
          activated_penalty_vec[bid]->compute_value(x.row(i), xd.row(i));
      penalty_deriv_and_hessian =
          activated_penalty_vec[bid]->compute_hessian(x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);

      penalty_val += penalty_val_i;
      d_penalty_dx += penalty_deriv_and_hessian.first.first;
      d_dt_d_penalty_dxd += penalty_deriv_and_hessian.first.second;
      d_penalty_contribution_dx += std::get<0>(penalty_deriv_and_hessian.second);
      d_penalty_contribution_dxd += std::get<1>(penalty_deriv_and_hessian.second);
      d_penalty_contribution_dxdd += std::get<2>(penalty_deriv_and_hessian.second);
    }

    /* Build full jacobian matrices*/
    dOmega_dx_temp << dOmega_dxp1, dOmega_dxp2;
    dOmega_dxd_temp << dOmega_dxdp1, dOmega_dxdp2;
    dOmega_dxdd_temp << dOmega_dxddp1, dOmega_dxddp2;

    penalty_contribution = d_dt_d_penalty_dxd - d_penalty_dx;

    // Need last chain rule term. Do multiplication tensor with dGinv_dx
    dOmega_dx = dOmega_dx_temp + (d_penalty_contribution_dx);
    dOmega_dxd = dOmega_dxd_temp + (d_penalty_contribution_dxd);
    dOmega_dxdd = dOmega_dxdd_temp + (d_penalty_contribution_dxdd);

    // Build large matrices that have the jacobian at each of the ps nodes for
    // better vectorized computation
    for (int AGHF_RHS_idx = 0; AGHF_RHS_idx < 2 * model.nv; AGHF_RHS_idx++)
    {
      int jac_idx = AGHF_RHS_idx * num_ps_nodes + i;

      AGHF_jac_x.row(jac_idx) =
          Eigen::kroneckerProduct(dOmega_dx.row(AGHF_RHS_idx), kron_ones);
      AGHF_jac_xd.row(jac_idx) =
          Eigen::kroneckerProduct(dOmega_dxd.row(AGHF_RHS_idx), kron_ones);
      AGHF_jac_xdd.row(jac_idx) =
          Eigen::kroneckerProduct(dOmega_dxdd.row(AGHF_RHS_idx), kron_ones);
    }
  }

  // Compute the full jacobian using chain rule to account for mixing ps terms
  AGHF_jac = AGHF_jac_x.array() * jac_aps.array() +
             AGHF_jac_xd.array() * jac_daps.array() +
             AGHF_jac_xdd.array() * jac_ddaps.array();
}