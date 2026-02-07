void AghfPybindWrapper::compute_PSAGHF_jac(const Eigen::Ref<MatX> x,
                                           const Eigen::Ref<MatX> xd,
                                           const Eigen::Ref<MatX> xdd,
                                           const int num_samples,
                                           const Eigen::Ref<MatX> x0_x0d_x0dd,
                                           const Eigen::Ref<MatX> xf_xfd_xfdd,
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

  // compute endpoint penalties
  d_penalty0_dx.setZero();
  d_dt_d_penalty0_dxd.setZero();
  d_penalty_contribution0_dx.setZero();
  d_penaltyf_dx.setZero();
  d_dt_d_penaltyf_dxd.setZero();
  d_penalty_contributionf_dx.setZero();

  x0p1 = x0_x0d_x0dd.row(0).head(model.nv);
  x0dp1 = x0_x0d_x0dd.row(1).head(model.nv);
  CRBA_D(x0p1, x0dp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++) 
  {
    penalty_deriv_and_hessian = activated_penalty_at_endpoint_vec[bid]->compute_hessian(x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H, H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
    d_penalty0_dx += penalty_deriv_and_hessian.first.first;
    d_penalty_contribution0_dx += std::get<0>(penalty_deriv_and_hessian.second);

  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++) 
  {

    penalty_deriv_and_hessian = activated_penalty_at_endpoint_vec[bid]->compute_hessian(xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H, H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
    d_penaltyf_dx += penalty_deriv_and_hessian.first.first;
    d_penalty_contributionf_dx += std::get<0>(penalty_deriv_and_hessian.second);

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

    CRBA_2D(xp1, xdp1, H, H_dot, dH_dq, ddH_ddq);

    // compute generalized forces related terms (Coriolis, centrifugal, gravity)
    pino::computeABADerivatives(
        model, data, xp1, xp2, zero_vec, dFD_dq, dFD_dv, H_inv);

    // Compute C
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;

    FD_0 = data.ddq;

    // compute derivatives of grouped Coriolis-Gravity Terms
    pino::computeRNEADerivatives(
        model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;

    // Define the contraction mapping.
    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {
        Eigen::IndexPair<int>(1, 0)};

    // Compute dHdot_dq and ddH_ddq*(xp2 - FD_0)
    xdp2_p_FD = (1 / scaling) * xdp2 - FD_0;
    get_Hdot_D(
        xdp1, ddH_ddq, xdp2_p_FD, contract_dims, dHdot_dq, ddH_ddxp1_xdp2_p_FD);

    // Use RNEA2D to compute double derivatives of grouped Coriolis-Gravity Term
    pino::ComputeRNEASecondOrderDerivatives(
        model, data, xp1, xp2, zero_vec, ddC_ddq, ddC_ddv, ddC_dqdv, du_dadq);

    // Define the permuation dimensions
    Eigen::array<int, 3> shuffle_dims = {0, 2, 1};
    ddC_dvdq = ddC_dqdv.shuffle(shuffle_dims);

    // Compute dHinv_dq
    Eigen::TensorMap<Eigen::Tensor<double, 2>> Hinv_tensor(
        H_inv.data(), model.nv, model.nv);
    Eigen::Tensor<double, 3> dHinv_dq_perm = -Hinv_tensor.contract(
        dH_dq.contract(Hinv_tensor, contract_dims), contract_dims);

    // permute dimesnions to get the tensor arranged in the right order
    dHinv_dq = dHinv_dq_perm.shuffle(shuffle_dims);

    // Use RNEA2D to compute double derivatives of ID
    // Note: Need to use FD_0 as the acceleration because you need the
    // acceleration that corresponds to FD with tau = 0, in order to get the
    // corresponding ID s.t. ID(FD) = I
    pino::ComputeRNEASecondOrderDerivatives(
        model, data, xp1, xp2, FD_0, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq);

    // Compute double derivatives of Forward dynamics using ID second
    // derivatives
    ABA_2D(dFD_dq, dFD_dv, H_inv, ddID_ddq, ddID_ddv, ddID_dqdv, dH_dq,
           ddFD_ddq, ddFD_ddv, ddFD_dqdv, ddFD_dudq);
    ddFD_dvdq = ddFD_dqdv.shuffle(shuffle_dims);

    get_HTH_terms(H, H_inv, dHinv_dq, HTH, HinvTHinv, HinvTHinv_dxp1);

    G.bottomRightCorner(model.nv, model.nv) = HTH;
    G_inv.bottomRightCorner(model.nv, model.nv) = HinvTHinv;

    // Compute gamma
    // gamma = H_dot * (H * xdp2 + C) + H * (H_dot * xdp2 + H * xddp2 + C_dot);
    gamma = H_dot * (H * xdp2 + scaling * C) +
            H * (H_dot * xdp2 + H * xddp2 + scaling * C_dot);

    // Compute dCdot_dxp1 and dCdot_dxp2
    get_Cdot_D(xdp1, xdp2, ddC_ddq, ddC_ddv, ddC_dqdv, ddC_dvdq, dCdot_dxp1,
               dCdot_dxp2);

    // compute dgamma_dxp1
    // H_xdp2_p_C = H * xdp2 + C;
    // Hdot_xdp2_p_H_xddp2_p_Cdot = H_dot * xdp2 + H * xddp2 + C_dot;
    H_xdp2_p_C = H * xdp2 + scaling * C;
    Hdot_xdp2_p_H_xddp2_p_Cdot = H_dot * xdp2 + H * xddp2 + scaling * C_dot;

    dH_dxp1_m_xdp2 = TensorVectorMult_3Dwith1D(xdp2, dH_dq, 1);
    dgamma_dxp1 =
        TensorVectorMult_3Dwith1D(H_xdp2_p_C, dHdot_dq, 1) +
        H_dot * (dH_dxp1_m_xdp2 + scaling * dC_dq) +
        TensorVectorMult_3Dwith1D(Hdot_xdp2_p_H_xddp2_p_Cdot, dH_dq, 1) +
        H * (TensorVectorMult_3Dwith1D(xdp2, dHdot_dq, 1) +
             TensorVectorMult_3Dwith1D(xddp2, dH_dq, 1) + scaling * dCdot_dxp1);

    // Compute the partials of Omega_1
    dOmega1_dxp1.block(model.nv, 0, model.nv, model.nv) =
        2 * (TensorVectorMult_3Dwith1D(gamma, HinvTHinv_dxp1, 1) +
             HinvTHinv * dgamma_dxp1);

    dOmega1_dxp2.block(model.nv, 0, model.nv, model.nv) =
        2 * HinvTHinv * scaling *
        (H_dot * dC_dv + H * dCdot_dxp2);  // 2 * HinvTHinv * dgamma_dxp2

    // twoC_p_2H_xdp2 = 2 * (C + H * xdp2);
    twoC_p_2H_xdp2 = 2 * (C + (1 / scaling) * H * xdp2);
    H_2C_p_2H_xdp2 = H * twoC_p_2H_xdp2;

    // Compute alpha terms
    neg_dFD_dq_T = -dFD_dq.transpose();
    neg_dFD_dv_T = -dFD_dv.transpose();

    alpha1 = neg_dFD_dq_T * H_2C_p_2H_xdp2;
    // alpha2 = neg_dFD_dv_T * H_2C_p_2H_xdp2;
    alpha2 = pow(scaling, 2) * neg_dFD_dv_T * H_2C_p_2H_xdp2;

    // Negate and transpose FD double derivatives for ease of subsequent
    // multiplication
    Eigen::array<int, 3> tensor_transpose_dims = {
        1, 0, 2};  // Define the tensor tranpose dimensions
    neg_ddFD_ddq_T = -ddFD_ddq.shuffle(tensor_transpose_dims);
    neg_ddFD_dqdv_T = -ddFD_dqdv.shuffle(tensor_transpose_dims);
    neg_ddFD_ddv_T = -ddFD_ddv.shuffle(tensor_transpose_dims);
    neg_ddFD_dvdq_T = -ddFD_dvdq.shuffle(tensor_transpose_dims);

    neg_dFD_dq = -dFD_dq;
    neg_dFD_dv = -dFD_dv;

    // Compute derivatives of alpha1
    dalpha_b_block = TensorVectorMult_3Dwith1D(twoC_p_2H_xdp2, dH_dq, 1) +
                     2 * H * (dC_dq + (1 / scaling) * dH_dxp1_m_xdp2);

    two_H_dC_dxp2 = 2 * H * dC_dv;

    d_alpha1_dxp1 =
        TensorVectorMult_3Dwith1D(H_2C_p_2H_xdp2, neg_ddFD_ddq_T, 1) +
        neg_dFD_dq_T * dalpha_b_block;

    d_alpha1_dxp2 =
        TensorVectorMult_3Dwith1D(H_2C_p_2H_xdp2, neg_ddFD_dqdv_T, 1) +
        neg_dFD_dq_T * two_H_dC_dxp2;

    // Compute derivatives of alpha2
    d_alpha2_dxp1 = pow(scaling, 2) * (TensorVectorMult_3Dwith1D(
                                           H_2C_p_2H_xdp2, neg_ddFD_dvdq_T, 1) +
                                       neg_dFD_dv_T * dalpha_b_block);

    d_alpha2_dxp2 = pow(scaling, 2) * (TensorVectorMult_3Dwith1D(
                                           H_2C_p_2H_xdp2, neg_ddFD_ddv_T, 1) +
                                       neg_dFD_dv_T * two_H_dC_dxp2);

    // Compute GAMMA
    dH_dxp1_xp2_p_FD = TensorVectorMult_3Dwith1D(xdp2_p_FD, dH_dq, 1);
    H_xdp2_p_FD = H * xdp2_p_FD;

    GAMMA = 2 * k_inv_diag * dH_dxp1_xp2_p_FD.transpose() * H_xdp2_p_FD;

    // Compute dGAMMA_dxp1
    Eigen::array<int, 3> GAMMA_shuffle_dims = {
        2, 0, 1};  // Define the permuation dimensions
    d_GAMMA_block_temp = TensorMatrixMult_3Dwith2D(neg_dFD_dq, dH_dq, 1, 0) +
                         ddH_ddxp1_xdp2_p_FD;
    d_GAMMA_block = d_GAMMA_block_temp.shuffle(GAMMA_shuffle_dims);

    dGAMMA_dxp1 =
        TensorVectorMult_3Dwith1D(H_xdp2_p_FD, d_GAMMA_block, 1) +
        dH_dxp1_xp2_p_FD.transpose() * (dH_dxp1_xp2_p_FD + H * neg_dFD_dq);

    // Compute dGAMMA_dxp2
    dH_dxp1_dFD_xp2_temp = TensorMatrixMult_3Dwith2D(neg_dFD_dv, dH_dq, 1, 0);
    dH_dxp1_dFD_xp2 = dH_dxp1_dFD_xp2_temp.shuffle(GAMMA_shuffle_dims);
    dGAMMA_dxp2 = TensorVectorMult_3Dwith1D(H_xdp2_p_FD, dH_dxp1_dFD_xp2, 1) +
                  dH_dxp1_xp2_p_FD.transpose() * H * neg_dFD_dv;

    xdp1_m_xp2 = (1 / scaling) * xdp1 - xp2;
    // xdp1_m_xp2 = xdp1 - xp2;

    // Compute the partials of (Omega_2 - Omega_3 + Omega_4) wrt xp1 as
    // dOmega234_dxp1
    dOmega234_dxp1.block(0, 0, model.nv, model.nv) =
        k_inv_diag * d_alpha1_dxp1 +   // from dOmega2_dxp1
        2 * k_inv_diag * dGAMMA_dxp1;  // from dOmega4_dxp1

    dOmega234_dxp1.block(model.nv, 0, model.nv, model.nv) =
        TensorVectorMult_3Dwith1D(
            alpha2, HinvTHinv_dxp1, 1) +  // from dOmega2_dxp1
        HinvTHinv * d_alpha2_dxp1 +       // from dOmega2_dxp1
        -2 * k * pow(scaling, 4) *
            TensorVectorMult_3Dwith1D(xdp1_m_xp2, HinvTHinv_dxp1,
                                      1);  // from dOmega3_dxp1

    // Compute the partials of (Omega_2 - Omega_3 + Omega_4) wrt xp2 as
    // dOmega234_dxp2
    dOmega234_dxp2.block(0, 0, model.nv, model.nv) =
        k_inv_diag * (d_alpha1_dxp2 +    // from dOmega2_dxp2
                      2 * dGAMMA_dxp2);  // from dOmega4_dxp2

    dOmega234_dxp2.block(model.nv, 0, model.nv, model.nv) =
        HinvTHinv * (d_alpha2_dxp2                     // from dOmega2_dxp2
                     + 2 * k_diag * pow(scaling, 4));  // from dOmega3_dxp2

    dOmega_dxp1 = dOmega1_dxp1 - dOmega234_dxp1;
    dOmega_dxp2 = dOmega1_dxp2 - dOmega234_dxp2;

    // Compute dgamma_dxdp1
    dgamma_dxdp1 =
        TensorVectorMult_3Dwith1D(H_xdp2_p_C, dH_dq, 1) +  // dH_dq_H_xdp2_p_C
        H * (dH_dxp1_m_xdp2 + scaling * dC_dq);

    // Compute dgamma_dxdp2
    dgamma_dxdp2 = H_dot * H + H * (H_dot + scaling * dC_dv);

    // Compute dOmega_dxdp1
    dOmega_dxdp1.block(model.nv, 0, model.nv, model.nv) =
        2 * HinvTHinv *
        (dgamma_dxdp1 + pow(scaling, 3) * k_diag);  // from dOmega1_dxdp1

    // Compute dGAMMA_dxdp2
    dH_dxp1_I_temp = TensorMatrixMult_3Dwith2D(eye_modelnv, dH_dq, 1, 0);
    dH_dxp1_I = dH_dxp1_I_temp.shuffle(GAMMA_shuffle_dims);

    dGAMMA_dxdp2 =
        (1 / scaling) * (TensorVectorMult_3Dwith1D(H_xdp2_p_FD, dH_dxp1_I, 1) +
                         dH_dxp1_xp2_p_FD.transpose() * H);

    dOmega_dxdp2.block(0, 0, model.nv, model.nv) =
        -2 * scaling * eye_modelnv +  // from dOmega1_dxdp1
        -2 * k_inv_diag *
            ((1 / scaling) * neg_dFD_dq_T *
                 HTH +       // from dOmega2_dxdp2 (dalpha1_dxdp2 term)
             dGAMMA_dxdp2);  // from dOmega4_dxdp2

    dOmega_dxdp2.block(model.nv, 0, model.nv, model.nv) =
        2 * HinvTHinv *
        (dgamma_dxdp2 +  // from dOmega1_dxdp2
         -scaling * neg_dFD_dv_T *
             HTH);  // from dOmega2_dxdp2 (dalpha2_dxdp2 term)

    dOmega_dxddp1.block(0, 0, model.nv, model.nv) = 2 * eye_modelnv;

    dOmega_dxddp2.block(model.nv, 0, model.nv, model.nv) = 2 * eye_modelnv;

    // Compute dGinv_dx
    Eigen::array<Eigen::Index, 3> offsets = {model.nv, model.nv, 0};
    Eigen::array<Eigen::Index, 3> extents = {model.nv, model.nv, model.nv};
    dGinv_dx.slice(offsets, extents) = HinvTHinv_dxp1;

    // Reset everything back to 0
    double penalty_val = 0;
    d_penalty_dx.setZero();
    d_dt_d_penalty_dxd.setZero();
    d_penalty_contribution_dx.setZero();
    d_penalty_contribution_dxd.setZero();
    d_penalty_contribution_dxdd.setZero();

    // compute ID second order derivatives again but with xdp2 only for input
    // constraints
    if (recompute_ID_2D)
    {
      ddID_ddq.setZero();
      ddID_ddv.setZero();
      ddID_dqdv.setZero();
      ddID_dadq.setZero();

      pino::ComputeRNEASecondOrderDerivatives(model, data, xp1, xp2, xdp2,
                                              ddID_ddq, ddID_ddv, ddID_dqdv,
                                              ddID_dadq);
    }

    // compute penalties
    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      // std::cout << "x: " << x.row(i) << std::endl;
      double penalty_val_i =
          activated_penalty_vec[bid]->compute_value(x.row(i), xd.row(i));
      penalty_deriv_and_hessian = activated_penalty_vec[bid]->compute_hessian(
          x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot, dHdot_dq, dH_dq,
          dCdot_dxp1, dCdot_dxp2, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq,
          dC_dq, dC_dv);

      penalty_val += penalty_val_i;
      d_penalty_dx += penalty_deriv_and_hessian.first.first;
      d_dt_d_penalty_dxd += penalty_deriv_and_hessian.first.second;
      d_penalty_contribution_dx +=
          std::get<0>(penalty_deriv_and_hessian.second);
      d_penalty_contribution_dxd +=
          std::get<1>(penalty_deriv_and_hessian.second);
      d_penalty_contribution_dxdd +=
          std::get<2>(penalty_deriv_and_hessian.second);
    }

    for (size_t bid = 0; bid < penalty_vec.size(); bid++)
    {
      // std::cout << "x: " << x.row(i) << std::endl;
      double penalty_val_i = penalty_vec[bid]->compute_value(x.row(i), xd.row(i), i);
      penalty_deriv_and_hessian = penalty_vec[bid]->compute_hessian(x.row(i), xd.row(i), i);

      penalty_val += penalty_val_i;
      d_penalty_dx += penalty_deriv_and_hessian.first.first;
      d_dt_d_penalty_dxd += penalty_deriv_and_hessian.first.second;
      d_penalty_contribution_dx +=
          std::get<0>(penalty_deriv_and_hessian.second);
      d_penalty_contribution_dxd +=
          std::get<1>(penalty_deriv_and_hessian.second);
      d_penalty_contribution_dxdd +=
          std::get<2>(penalty_deriv_and_hessian.second);
    }

    /* Build full jacobian matrices*/
    dOmega_dx_temp << dOmega_dxp1, dOmega_dxp2;
    dOmega_dxd_temp << dOmega_dxdp1, dOmega_dxdp2;
    dOmega_dxdd_temp << dOmega_dxddp1, dOmega_dxddp2;

    penalty_contribution = d_dt_d_penalty_dxd - d_penalty_dx;
    penalty_contribution0 = d_dt_d_penalty0_dxd - (D(Eigen::last, num_ps_nodes - i) * d_penalty0_dx);
    penalty_contributionf = d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx);

    // Need last chain rule term. Do multiplication tensor with dGinv_dx
    dOmega_dx = dOmega_dx_temp + (G_inv * d_penalty_contribution_dx) + TensorVectorMult_3Dwith1D(penalty_contribution, dGinv_dx, 1) + 
                                 (G_inv * (pow(D(Eigen::last, num_ps_nodes - i), 2) * d_penalty_contribution0_dx)) + TensorVectorMult_3Dwith1D(penalty_contribution0, dGinv_dx, 1) + 
                                 (G_inv * (pow(D(0, num_ps_nodes - i), 2) * d_penalty_contributionf_dx)) + TensorVectorMult_3Dwith1D(penalty_contributionf, dGinv_dx, 1);
    dOmega_dxd = dOmega_dxd_temp + (G_inv * d_penalty_contribution_dxd);
    dOmega_dxdd = dOmega_dxdd_temp + (G_inv * d_penalty_contribution_dxdd);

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