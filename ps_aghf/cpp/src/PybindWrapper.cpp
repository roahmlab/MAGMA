#ifndef PYBIND_WRAPPER_CPP
#define PYBIND_WRAPPER_CPP

#include "PybindWrapper.h"

using Eigen::placeholders::last;

AghfPybindWrapper::AghfPybindWrapper(double k_val, int N_val)
{
  k = k_val;
  N = N_val;
}
//build process takes 5000 years and i strongly suspect this might be causing it
AghfPybindWrapper::AghfPybindWrapper(const std::string &urdf_filename,
                                     double k_val,
                                     const Eigen::Ref<VecX> j_type_val,
                                     Eigen::Ref<MatX> D_val,
                                     Eigen::Ref<MatX> D2_val,
                                     double scaling_val,
                                     int fixed_end_joint_force_mode,
                                     bool use_jacobian)
{
  // Initialization
  k = k_val;
  j_type = j_type_val;
  scaling = scaling_val;

  D = D_val;
  D2 = D2_val;
  num_ps_nodes = D.rows() - 2;

  // If no fixed end joint force mode is set, build the model as is, if it is
  // set however, build two models, one to use for computing the forces at the
  // end effector and the other to use for the rest of the computations
  if (fixed_end_joint_force_mode == 0)
  {
    pino::urdf::buildModel(urdf_filename, model);
    data = pino::Data(model);

    // std::cout << "Joint names for full model no flag: " << std::endl;
    // for (pinocchio::JointIndex joint_id = 0;
    //      joint_id < (pinocchio::JointIndex)model.njoints; ++joint_id)
    // {
    //   std::cout << "Joint idx: " << joint_id
    //             << ", Name: " << model.names[joint_id] << std::endl;
    // }
  }
  else
  {
    pino::urdf::buildModel(urdf_filename, model_end_joint_forces);
    data_end_joint_forces = pino::Data(model_end_joint_forces);
    Eigen::VectorXd init_joint_config =
        Eigen::VectorXd::Zero(model_end_joint_forces.nv);

    // Build reduced model where the last joint is fixed to not be able to
    // actuate that joint as is the case in reality
    std::vector<pinocchio::JointIndex> joints_to_lock_by_id = {
        (pinocchio::JointIndex)model_end_joint_forces.nv};
    pinocchio::buildReducedModel(
        model_end_joint_forces, joints_to_lock_by_id,
        Eigen::VectorXd::Zero(model_end_joint_forces.nv), model);

    data = pino::Data(model);

    //   std::cout << "Joint names for forces model: " << std::endl;
    //   for (pinocchio::JointIndex joint_id = 0;
    //        joint_id < (pinocchio::JointIndex)model_end_joint_forces.njoints;
    //        ++joint_id)
    //   {
    //     std::cout << "Joint idx: " << joint_id
    //               << ", Name: " << model_end_joint_forces.names[joint_id]
    //               << std::endl;
    //   }

    //   std::cout << "Joint names for fixed joint model: " << std::endl;
    //   for (pinocchio::JointIndex joint_id = 0;
    //        joint_id < (pinocchio::JointIndex)model.njoints; ++joint_id)
    //   {
    //     std::cout << "Joint idx: " << joint_id
    //               << ", Name: " << model.names[joint_id] << std::endl;
    //   }
  }

  // define gravity explicitly
  model.gravity.linear()(2) = -9.81;

  // Define a model to compute H_dot
  Xtree.resize(model.nv);
  I.resize(model.nv);
  Xup.resize(model.nv);
  dXupdt.resize(model.nv);
  S.resize(model.nv);
  IC.resize(model.nv);
  dICdt.resize(model.nv);

  for (size_t i = 0; i < model.nv; i++)
  {
    int pid = i + 1;
    Xtree(i).setZero();
    Xtree(i).topLeftCorner<3, 3>() =
        model.jointPlacements[pid].rotation().transpose();
    Xtree(i).bottomRightCorner<3, 3>() =
        model.jointPlacements[pid].rotation().transpose();
    Xtree(i).bottomLeftCorner<3, 3>() =
        -model.jointPlacements[pid].rotation().transpose() *
        skew(model.jointPlacements[pid].translation());

    I(i).setZero();
    Eigen::Matrix3d Cbar = skew(model.inertias[pid].lever());
    I(i).topLeftCorner<3, 3>() =
        model.inertias[pid].inertia().matrix() +
        model.inertias[pid].mass() * Cbar * Cbar.transpose();
    I(i).topRightCorner<3, 3>() = model.inertias[pid].mass() * Cbar;
    I(i).bottomLeftCorner<3, 3>() =
        model.inertias[pid].mass() * Cbar.transpose();
    I(i).bottomRightCorner<3, 3>() =
        model.inertias[pid].mass() * Eigen::Matrix3d::Identity();
  }

  // Preallocate memory for the intermediate variables
  zero_vec = VecX::Zero(model.nv);

  // Allocate joint configuration as well as joint velocity and torque
  xp1 = VecX::Zero(model.nv);
  xp2 = VecX::Zero(model.nv);
  xdp1 = VecX::Zero(model.nv);
  xdp2 = VecX::Zero(model.nv);
  xddp1 = VecX::Zero(model.nv);
  xddp2 = VecX::Zero(model.nv);

  x0p1 = VecX::Zero(model.nv);
  x0dp1 = VecX::Zero(model.nv);
  xfp1 = VecX::Zero(model.nv);
  xfdp1 = VecX::Zero(model.nv);

  k_diag = MatX::Identity(model.nv, model.nv) * k;
  k_inv_diag = MatX::Identity(model.nv, model.nv) / k;

  FD_0 = VecX::Zero(model.nv);
  dFD_dq = MatX::Zero(model.nv, model.nv);
  dFD_dv = MatX::Zero(model.nv, model.nv);

  C = VecX::Zero(model.nv);
  C_dot = VecX::Zero(model.nv);

  dC_dq = MatX::Zero(model.nv, model.nv);
  dC_dv = MatX::Zero(model.nv, model.nv);
  dC_da = MatX::Zero(model.nv, model.nv);

  dID_dq = MatX::Zero(model.nv, model.nv);
  dID_dv = MatX::Zero(model.nv, model.nv);
  dID_da = MatX::Zero(model.nv, model.nv);

  G = MatX::Zero(2 * model.nv, 2 * model.nv);
  G.topLeftCorner(model.nv, model.nv) = k_diag;
  G_inv = MatX::Zero(2 * model.nv, 2 * model.nv);
  G_inv.topLeftCorner(model.nv, model.nv) = k_inv_diag;
  G_inv_dL_dx = VecX::Zero(2 * model.nv);
  G_inv_dL_dxd = VecX::Zero(2 * model.nv);
  G_inv_d_dt_dL_dxd = VecX::Zero(2 * model.nv);
  G_inv_dLprime_dx = VecX::Zero(2 * model.nv);
  G_inv_d_dt_dLprime_dxd = VecX::Zero(2 * model.nv);

  // Omegas
  Omega_1 = VecX::Zero(2 * model.nv);
  Omega_2 = VecX::Zero(2 * model.nv);
  Omega_3 = VecX::Zero(2 * model.nv);
  Omega_4 = VecX::Zero(2 * model.nv);

  // penalty stuff
  barriers_vec.clear();
  activated_penalty_vec.clear();
  penalty_vec.clear();
  penalty_value = 1;
  d_penalty_dx = VecX::Zero(2 * model.nv);
  d_penalty0_dx = VecX::Zero(2 * model.nv);
  d_penaltyf_dx = VecX::Zero(2 * model.nv);
  d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);
  d_dt_d_penalty0_dxd = VecX::Zero(2 * model.nv);
  d_dt_d_penaltyf_dxd = VecX::Zero(2 * model.nv);

  // Initialize Mass matrix related terms
  H = MatX::Zero(model.nv, model.nv);
  H_dot = MatX::Zero(model.nv, model.nv);
  H_inv = MatX::Zero(model.nv, model.nv);
  HinvTHinv = MatX::Zero(model.nv, model.nv);
  HTH = MatX::Zero(model.nv, model.nv);

  /*********** JACOBIAN MATRICES *********/
  if (use_jacobian)
  {
    D_ps = D.block(1, 1, num_ps_nodes, num_ps_nodes);
    D2_ps = D2.block(1, 1, num_ps_nodes, num_ps_nodes);

    // Add other model properties to compute dH/dq and ddH/ddq
    dXupdq.resize(model.nv);
    ddXupddq.resize(model.nv);

    // penalty stuff
    d_penalty_contribution_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    d_penalty_contribution0_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    d_penalty_contributionf_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    d_penalty_contribution_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    d_penalty_contribution_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    recompute_ID_2D = false;
    penalty_deriv_and_hessian =
        std::make_pair(std::make_pair(zero_vec, zero_vec),
                       std::make_tuple(zero_mat, zero_mat, zero_mat));

    zero_mat = Eigen::MatrixXd::Zero(model.nv, model.nv);

    // Mass Matrix Derivatives
    dH_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddH_ddq = Eigen::Tensor<double, 4>(model.nv, model.nv, model.nv, model.nv);
    dHinv_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    // Grouped Coriolis-Gravity term Second Derivatives
    ddC_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_dvdq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    du_dadq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    // Forward Dynamics Second Derivatives
    ddFD_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_dudq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_dvdq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    // Inverse Dynamics Second Derivatives
    ddID_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddID_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddID_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddID_dadq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    // Mass matrix inverse derivatives and G inverse derivatives
    HinvTHinv_dxp1 = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dGinv_dx =
        Eigen::Tensor<double, 3>(2 * model.nv, 2 * model.nv, 2 * model.nv);
    dGinv_dx.setZero();

    // First derivatives of the Time derivative Grouped Coriolis-Gravity term
    dCdot_dxp1 = MatX::Zero(model.nv, model.nv);
    dCdot_dxp2 = MatX::Zero(model.nv, model.nv);

    // Jacobian intermediate variables
    gamma = VecX::Zero(model.nv);
    dHdot_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dgamma_dxp1 = MatX::Zero(model.nv, model.nv);
    H_xdp2_p_C = VecX::Zero(model.nv);
    Hdot_xdp2_p_H_xddp2_p_Cdot = VecX::Zero(model.nv);
    H_2C_p_2H_xdp2 = VecX::Zero(model.nv);
    twoC_p_2H_xdp2 = VecX::Zero(model.nv);
    dH_dxp1_m_xdp2 = MatX::Zero(model.nv, model.nv);

    dOmega1_dxp1 =
        MatX::Zero(2 * model.nv, model.nv);  // d/dxp1 (Ginv*d/dt (dL/dxd) )
    dOmega1_dxp2 =
        MatX::Zero(2 * model.nv, model.nv);  // d/dxp2 (Ginv*d/dt (dL/dxd) )
    dOmega234_dxp1 =
        MatX::Zero(2 * model.nv, model.nv);  // d/dxp1 (Ginv * (dL/dx) )
    dOmega234_dxp2 =
        MatX::Zero(2 * model.nv, model.nv);  // d/dxp2 (Ginv * (dL/dx) )

    neg_dFD_dq_T = MatX::Zero(model.nv, model.nv);
    neg_dFD_dv_T = MatX::Zero(model.nv, model.nv);

    neg_ddFD_ddq_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    neg_ddFD_dqdv_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    neg_ddFD_ddv_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    neg_ddFD_dvdq_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    // alpha terms
    alpha1 = VecX::Zero(model.nv);
    alpha2 = VecX::Zero(model.nv);
    dalpha_b_block =
        MatX::Zero(model.nv, model.nv);  // dH_dq(:,:,:) * twoC_p_2H_xdp2;

    // GAMMA terms
    xdp2_p_FD = VecX::Zero(model.nv);
    dH_dxp1_xp2_p_FD = MatX::Zero(model.nv, model.nv);
    GAMMA = VecX::Zero(model.nv);
    ddH_ddxp1_xdp2_p_FD =
        Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    d_GAMMA_block_temp = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    d_GAMMA_block = Eigen::Tensor<double, 3>(
        model.nv, model.nv,
        model.nv);  // dH_dxp1 * d_FD_xp1 + ddH_ddxp1 * (xdp2 - FD_0)
    d_GAMMA_dxp1 = MatX::Zero(model.nv, model.nv);
    neg_dFD_dq = MatX::Zero(model.nv, model.nv);
    dGAMMA_dxp1 = MatX::Zero(model.nv, model.nv);
    dGAMMA_dxp2 = MatX::Zero(model.nv, model.nv);
    dGAMMA_dxdp2 = MatX::Zero(model.nv, model.nv);
    H_xdp2_p_FD = VecX::Zero(model.nv);

    xdp1_m_xp2 = VecX::Zero(model.nv);

    d_alpha1_dxp1 = MatX::Zero(model.nv, model.nv);
    d_alpha2_dxp1 = MatX::Zero(model.nv, model.nv);
    d_alpha1_dxp2 = MatX::Zero(model.nv, model.nv);
    d_alpha2_dxp2 = MatX::Zero(model.nv, model.nv);

    two_H_dC_dxp2 = VecX::Zero(model.nv);

    dOmega_dxp1 = MatX::Zero(2 * model.nv, model.nv);
    dOmega_dxp2 = MatX::Zero(2 * model.nv, model.nv);
    dOmega_dxdp1 = MatX::Zero(2 * model.nv, model.nv);
    dOmega_dxdp2 = MatX::Zero(2 * model.nv, model.nv);
    dOmega_dxddp1 = MatX::Zero(2 * model.nv, model.nv);
    dOmega_dxddp2 = MatX::Zero(2 * model.nv, model.nv);

    dOmega_dx_temp = MatX::Zero(2 * model.nv, 2 * model.nv);
    dOmega_dxd_temp = MatX::Zero(2 * model.nv, 2 * model.nv);
    dOmega_dxdd_temp = MatX::Zero(2 * model.nv, 2 * model.nv);
    dOmega_dx = MatX::Zero(2 * model.nv, 2 * model.nv);
    dOmega_dxd = MatX::Zero(2 * model.nv, 2 * model.nv);
    dOmega_dxdd = MatX::Zero(2 * model.nv, 2 * model.nv);
    penalty_contribution = VecX::Zero(2 * model.nv);
    penalty_contribution0 = VecX::Zero(2 * model.nv);
    penalty_contributionf = VecX::Zero(2 * model.nv);

    dgamma_dxdp1 = MatX::Zero(model.nv, model.nv);
    dgamma_dxdp2 = MatX::Zero(model.nv, model.nv);

    dH_dxp1_I_temp = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dH_dxp1_I = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    eye_modelnv = MatX::Identity(model.nv, model.nv);
    eye_num_ps = MatX::Identity(num_ps_nodes, num_ps_nodes);

    kron_ones = Eigen::RowVectorXd::Constant(num_ps_nodes, 1);

    AGHF_jac_x =
        MatX::Zero(2 * model.nv * num_ps_nodes, 2 * model.nv * num_ps_nodes);
    AGHF_jac_xd =
        MatX::Zero(2 * model.nv * num_ps_nodes, 2 * model.nv * num_ps_nodes);
    AGHF_jac_xdd =
        MatX::Zero(2 * model.nv * num_ps_nodes, 2 * model.nv * num_ps_nodes);

    jac_aps = eye_num_ps.replicate(2 * model.nv, 2 * model.nv);
    jac_daps = D_ps.replicate(2 * model.nv, 2 * model.nv);
    jac_ddaps = D2_ps.replicate(2 * model.nv, 2 * model.nv);
  }
}

// Tensor Util functions
Eigen::Tensor<double, 3> AghfPybindWrapper::TensorMatrixMult_3Dwith2D(
    Eigen::Ref<MatX> mat2D,
    Eigen::Tensor<double, 3> &tensor3D,
    int tensor_mult_dim,
    int matrix_mult_dim)
{
  if (matrix_mult_dim > 1 || tensor_mult_dim > 2)
  {
    throw std::invalid_argument(
        "Invalid tensor multiplication indices. The input mutliplication "
        "dimsension exceeds the size of the tensor or matrix");
  }

  // convert mat2D to a 2D tensor for contraction
  Eigen::TensorMap<Eigen::Tensor<double, 2>> mat2D_tensor(
      mat2D.data(), mat2D.rows(), mat2D.cols());

  // Define the contraction mapping.
  Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {
      Eigen::IndexPair<int>(tensor_mult_dim, matrix_mult_dim)};

  // for tensor_mult_dim = 1 and matrix_mult_dim = 0
  // tensor3D (I,J,K) x mat2D (J,L) = Outputtensor3D (I,K,L)
  Eigen::Tensor<double, 3> Outputtensor3D_temp =
      tensor3D.contract(mat2D_tensor, contract_dims);

  // Define the permutation dimensions
  Eigen::array<int, 3> shuffle_dims = {0, 2, 1};

  // permute dimensions to get the tensor arranged in the
  // right order (I,L,K)
  Eigen::Tensor<double, 3> Outputtensor3D =
      Outputtensor3D_temp.shuffle(shuffle_dims);

  return Outputtensor3D;
}

Eigen::Tensor<double, 3> AghfPybindWrapper::TensorMatrixMult_2Dwith3D(
    Eigen::Ref<MatX> mat2D,
    Eigen::Tensor<double, 3> &tensor3D,
    int tensor_mult_dim,
    int matrix_mult_dim)
{
  if (matrix_mult_dim > 1 || tensor_mult_dim > 2)
  {
    throw std::invalid_argument(
        "Invalid tensor multiplication indices. The input mutliplication "
        "dimsension exceeds the size of the tensor or matrix");
  }

  // convert mat2D to a 2D tensor for contraction
  Eigen::TensorMap<Eigen::Tensor<double, 2>> mat2D_tensor(
      mat2D.data(), mat2D.rows(), mat2D.cols());

  // Define the contraction mapping.
  Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {
      Eigen::IndexPair<int>(matrix_mult_dim, tensor_mult_dim)};

  // for tensor_mult_dim = 0 and  matrix_mult_dim = 1,
  // mat2D (I,J) x tensor3D (J,K,L) = Outputtensor3D (I,K,L)
  Eigen::Tensor<double, 3> Outputtensor3D =
      mat2D_tensor.contract(tensor3D, contract_dims);

  return Outputtensor3D;
}

Eigen::MatrixXd AghfPybindWrapper::TensorVectorMult_3Dwith1D(
    Eigen::Ref<VecX> vec1D,
    Eigen::Tensor<double, 3> &tensor3D,
    int tensor_mult_dim)
{
  if (tensor_mult_dim > 2)
  {
    throw std::invalid_argument(
        "Invalid tensor multiplication indices. The input mutliplication "
        "dimsension exceeds the size of the tensor ");
  }

  // convert vec1D to a 1D tensor for contraction
  Eigen::TensorMap<Eigen::Tensor<double, 1>> vec1D_tensor(
      vec1D.data(), vec1D.size());

  // Define the contraction mapping.
  Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {
      Eigen::IndexPair<int>(tensor_mult_dim, 0)};

  // for tensor_mult_dim = 1, tensor3D (I,J,K) x mat2D (J) = Outputtensor3D
  // (I,K)
  Eigen::Tensor<double, 2> OutputTensor2D_temp =
      tensor3D.contract(vec1D_tensor, contract_dims);

  // convert 2D tensor to a matrix
  Eigen::Map<Eigen::MatrixXd> OutputTensor2D(
      OutputTensor2D_temp.data(), tensor3D.dimension(0), tensor3D.dimension(1));

  return OutputTensor2D;
}

// AGHF functions
void AghfPybindWrapper::set_activated_obstacles(
    const py::array_t<double> obstaclesInfo_inp,
    const double c_cons_inp,
    const double k_cons_inp)
{
  py::buffer_info info = obstaclesInfo_inp.request();

  // std::cout << "Setting activated obstacles" << std::endl;

  if (info.ndim != 2)
  {
    throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
  }

  if (info.shape[1] != 4)
  {
    throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
  }

  MatX obstaclesInfo =
      MatX::Map((double *)info.ptr, info.shape[0], info.shape[1]);

  activated_penalty_vec.push_back(
      std::make_unique<ActivatedSphereAvoidancePenalty>(
          model, data, k_cons_inp, c_cons_inp, obstaclesInfo));
  // activate_penalty will have only one component that contain all obstacle
  // information, need to discuss the format here
  // TODO::code modified from here
  int num_obstacles = obstaclesInfo.rows();
  if (obstaclesInfo.cols() != 4)
  {
    throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
  }

  std::cout << obstaclesInfo << std::endl;
  for (int i = 0; i < num_obstacles; i++)
  {
    // std::cout << "at " << i << "th obs, the radius is: " << obstaclesInfo(i,
    // 3) << std::endl; std::cout << "at " << i << "th obs, the original center
    // is \n" << obstaclesInfo.block(i, 0, 1, 3) << std::endl; std::cout << "at
    // " << i << "th obs, the correct center should be \n" <<
    // obstaclesInfo.block(i, 0, 1, 2) << std::endl;
    sphere_ineq_cons_vec.push_back(std::make_unique<SphereInequalityConstraint>(
        model, obstaclesInfo(i, 3),
        obstaclesInfo.block(i, 0, 1, 3)
            .transpose()  // model, radius, obs_center, refer to
                          // ActivatedSphereAvoidancePenalty.cpp line 39
        ));
  }
  // TODO
}

void AghfPybindWrapper::set_activated_box_obstacles(
    const std::vector<Vec3> &box_center_mat_inp,
    const std::vector<Vec3> &box_orientation_mat_inp,
    const std::vector<Vec3> &box_size_inp,
    const std::vector<double> &joint_sphere_radius_vec_inp,
    const double c_cons_inp,
    const double k_cons_inp)
{
  // Ensure all input vectors have the same size
  if (box_center_mat_inp.size() != box_orientation_mat_inp.size() ||
      box_center_mat_inp.size() != box_size_inp.size())
  {
    throw std::invalid_argument(
        "Input vectors (box_center_mat_inp, box_orientation_mat_inp, "
        "box_size_inp) must have the same size.");
  }

  // Check the size of joint_sphere_radius_vec_inp
  if (joint_sphere_radius_vec_inp.size() != model.nv)
  {
    throw std::invalid_argument(
        "The size of joint_sphere_radius_vec_inp must match model.nv.");
  }

  activated_penalty_vec.push_back(
      std::make_unique<ActivatedBoxAvoidancePenalty>(
          model, data, k_cons_inp, c_cons_inp, box_center_mat_inp,
          box_orientation_mat_inp, box_size_inp, joint_sphere_radius_vec_inp));

  // This is code required for the constraints checker
  joint_sphere_radius_vec = joint_sphere_radius_vec_inp;

  int num_obstacles = box_center_mat_inp.size();
  std::cout << "Box num_obstacles: " << num_obstacles << std::endl;

  for (int i = 0; i < num_obstacles; i++)
  {
    Vec3 rpy = box_orientation_mat_inp[i];
    Mat3 R = (Eigen::AngleAxisd(rpy[2], Vec3::UnitZ()) *
              Eigen::AngleAxisd(rpy[1], Vec3::UnitY()) *
              Eigen::AngleAxisd(rpy[0], Vec3::UnitX()))
                 .matrix();
    box_ineq_cons_vec.push_back(std::make_unique<BoxInequalityConstraint>(
        model, box_center_mat_inp[i], R, box_size_inp[i]));
  }
  std::cout << "box_ineq_cons_vec.size(): " << box_ineq_cons_vec.size()
            << std::endl;
}

void AghfPybindWrapper::set_obstacles(
    const py::array_t<double> obstaclesInfo_inp, const double tau)
{
  py::buffer_info info = obstaclesInfo_inp.request();

  if (info.ndim != 2)
  {
    throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
  }

  if (info.shape[1] != 4)
  {
    throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
  }

  if (tau <= 0)
  {
    throw std::invalid_argument("tau must be positive!");
  }

  MatX obstaclesInfo =
      MatX::Map((double *)info.ptr, info.shape[0], info.shape[1]);

  barriers_vec.push_back(std::make_unique<SphereObstacleAvoidanceBarrier>(
      model, data, tau, obstaclesInfo));
}

void AghfPybindWrapper::set_state_limits(
    const Eigen::Ref<VecX> stateLimitsLower_inp,
    const Eigen::Ref<VecX> stateLimitsUpper_inp,
    const double tau)
{
  if (stateLimitsLower_inp.size() != model.nq + model.nv ||
      stateLimitsUpper_inp.size() != model.nq + model.nv)
  {
    throw std::invalid_argument(
        "lower state limits or upper state limits has wrong dimensions!");
  }

  if (tau <= 0)
  {
    throw std::invalid_argument("tau must be positive!");
  }

  barriers_vec.push_back(std::make_unique<StateLimitsBarrier>(
      stateLimitsLower_inp, stateLimitsUpper_inp, tau));
}

void AghfPybindWrapper::set_activated_state_limits(
    const Eigen::Ref<VecX> stateLimitsLower_inp,
    const Eigen::Ref<VecX> stateLimitsUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp)
{
  if (stateLimitsLower_inp.size() != model.nq + model.nv ||
      stateLimitsUpper_inp.size() != model.nq + model.nv)
  {
    throw std::invalid_argument(
        "lower state limits or upper state limits has wrong dimensions!");
  }

  if (c_cons_inp <= 0)
  {
    throw std::invalid_argument("c_cons_inp must be positive!");
  }

  if (k_cons_inp <= 0)
  {
    throw std::invalid_argument("k_cons_inp must be positive!");
  }

  // lower limit on the state
  activated_penalty_vec.push_back(std::make_unique<ActivatedStateLimitsPenalty>(
      stateLimitsLower_inp, c_cons_inp,
      k_cons_inp));  // if everthing is only pushed once, why use a vector
                     // instead of a single pointer?
  // TODO::
  for (int i = 0; i < stateLimitsLower_inp.size(); i++)
  {
    lower_diff_ineq_cons_vec.push_back(
        std::make_unique<LowerDifferenceInequalityConstraint>(
            stateLimitsLower_inp(i)));
  }
  // TODO

  // upper limit on the state
  activated_penalty_vec.push_back(std::make_unique<ActivatedStateLimitsPenalty>(
      stateLimitsUpper_inp, c_cons_inp, k_cons_inp));

  // TODO::
  for (int i = 0; i < stateLimitsUpper_inp.size(); i++)
  {
    upper_diff_ineq_cons_vec.push_back(
        std::make_unique<UpperDifferenceInequalityConstraint>(
            stateLimitsUpper_inp(i)));
  }
  // TODO
}

void AghfPybindWrapper::set_activated_input_limits(
    const Eigen::Ref<VecX> inputLimitsLower_inp,
    const Eigen::Ref<VecX> inputLimitsUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp)
{
  if (inputLimitsLower_inp.size() != model.nv ||
      inputLimitsUpper_inp.size() != model.nv)
  {
    throw std::invalid_argument(
        "Lower input limits or upper input limits has wrong dimensions.");
  }

  if (c_cons_inp <= 0)
  {
    throw std::invalid_argument("c_cons_inp must be positive!");
  }

  if (k_cons_inp <= 0)
  {
    throw std::invalid_argument("k_cons_inp must be positive!");
  }

  activated_penalty_vec.push_back(std::make_unique<ActivatedInputLimitsPenalty>(
      model, data, inputLimitsLower_inp, c_cons_inp, k_cons_inp));

  for (int i = 0; i < inputLimitsLower_inp.size(); i++)
  {
    lower_diff_input_ineq_cons_vec.push_back(
        std::make_unique<LowerDifferenceInequalityConstraint>(
            inputLimitsLower_inp(i)));
  }

  activated_penalty_vec.push_back(std::make_unique<ActivatedInputLimitsPenalty>(
      model, data, inputLimitsUpper_inp, c_cons_inp, k_cons_inp));

  for (int i = 0; i < inputLimitsUpper_inp.size(); i++)
  {
    upper_diff_input_ineq_cons_vec.push_back(
        std::make_unique<UpperDifferenceInequalityConstraint>(
            inputLimitsUpper_inp(i)));
  }
  // set flag to recompute inverse dynamics second derivatives when constructing
  // AGHF jacobian
  recompute_ID_2D = true;
}

void AghfPybindWrapper::set_q_trajectory_penalty(
    const Eigen::Ref<MatX> q_traj_inp, int num_samples, double k_cons_inp)
{
  if (q_traj_inp.rows() != num_samples || q_traj_inp.cols() != model.nv)
  {
    throw std::invalid_argument("q_traj_inp has wrong dimensions!");
  }

  if (k_cons_inp <= 0)
  {
    throw std::invalid_argument("k_cons_inp must be positive!");
  }

  std::cout << "About to pushback q traj penalty" << std::endl;
  penalty_vec.push_back(std::make_unique<TrajectoryTrackingPenalty>(
      model, q_traj_inp, k_cons_inp));

  std::cout << "After pushback to penalty vec" << std::endl;
}

void AghfPybindWrapper::set_activated_input_limits_endpoint(
    const Eigen::Ref<VecX> inputLimitsEndpointLower_inp,
    const Eigen::Ref<VecX> inputLimitsEndpointUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp)

{
  if (inputLimitsEndpointLower_inp.size() != model.nv ||
      inputLimitsEndpointUpper_inp.size() != model.nv)
  {
    throw std::invalid_argument(
        "Lower input limits or upper input limits has wrong dimensions.");
  }

  if (c_cons_inp <= 0)
  {
    throw std::invalid_argument("c_cons_inp must be positive!");
  }

  if (k_cons_inp <= 0)
  {
    throw std::invalid_argument("k_cons_inp must be positive!");
  }

  activated_penalty_at_endpoint_vec.push_back(
      std::make_unique<ActivatedInputLimitsEndpointPenalty>(
          model, data, inputLimitsEndpointLower_inp, c_cons_inp, k_cons_inp));

  for (int i = 0; i < inputLimitsEndpointLower_inp.size(); i++)
  {
    lower_diff_input_endpoint_ineq_cons_vec.push_back(
        std::make_unique<LowerDifferenceInequalityConstraint>(
            inputLimitsEndpointLower_inp(i)));
  }

  activated_penalty_at_endpoint_vec.push_back(
      std::make_unique<ActivatedInputLimitsEndpointPenalty>(
          model, data, inputLimitsEndpointUpper_inp, c_cons_inp, k_cons_inp));

  for (int i = 0; i < inputLimitsEndpointUpper_inp.size(); i++)
  {
    upper_diff_input_endpoint_ineq_cons_vec.push_back(
        std::make_unique<UpperDifferenceInequalityConstraint>(
            inputLimitsEndpointUpper_inp(i)));
  }
}

void AghfPybindWrapper::set_activated_accel_limits_endpoint(
    const Eigen::Ref<VecX> accelLimitsEndpointLower_inp,
    const Eigen::Ref<VecX> accelLimitsEndpointUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp)
{
  if (accelLimitsEndpointLower_inp.size() != model.nv ||
      accelLimitsEndpointUpper_inp.size() != model.nv)
  {
    throw std::invalid_argument(
        "Lower accel limits or upper accel limits has wrong dimensions.");
  }

  if (c_cons_inp <= 0)
  {
    throw std::invalid_argument("c_cons_inp must be positive!");
  }

  if (k_cons_inp <= 0)
  {
    throw std::invalid_argument("k_cons_inp must be positive!");
  }

  activated_penalty_at_endpoint_vec.push_back(
      std::make_unique<ActivatedAccelLimitsEndpointPenalty>(
          model, data, accelLimitsEndpointLower_inp, c_cons_inp, k_cons_inp));

  activated_penalty_at_endpoint_vec.push_back(
      std::make_unique<ActivatedAccelLimitsEndpointPenalty>(
          model, data, accelLimitsEndpointUpper_inp, c_cons_inp, k_cons_inp));
}

void AghfPybindWrapper::CRBA_D(const Eigen::Ref<VecX> xp1,
                               const Eigen::Ref<VecX> xp2)
{
  Matrix6 XJ, dXJdq;
  for (size_t j = 0; j < model.nv; j++)
  {
    jcalc(XJ, dXJdq, S(j), j_type(j), xp1(j), xp2(j));
    Xup(j) = XJ * Xtree(j);
    dXupdt(j) = dXJdq * Xtree(j);
  }

  // Calculate composite inertia recursively
  IC = I;
  for (size_t j = 0; j < model.nv; j++)
  {
    dICdt(j).setZero();
  }

  for (int j = model.nv - 1; j >= 0; j--)
  {
    if (model.parents[j] >= 0 && model.parents[j] != j)
    {
      IC(model.parents[j]) += Xup(j).transpose() * IC(j) * Xup(j);
      dICdt(model.parents[j]) += Xup(j).transpose() * IC(j) * dXupdt(j) +
                                 Xup(j).transpose() * dICdt(j) * Xup(j) +
                                 dXupdt(j).transpose() * IC(j) * Xup(j);
    }
  }

  for (size_t j = 0; j < model.nv; j++)
  {
    Vector6 fh = IC(j) * S(j);
    Vector6 dfhdt = dICdt(j) * S(j);

    H(j, j) = S(j).transpose() * fh;
    H_dot(j, j) = S(j).transpose() * dfhdt;

    size_t k = j;
    while (model.parents[k] >= 0 && model.parents[k] != k)
    {
      dfhdt = dXupdt(k).transpose() * fh + Xup(k).transpose() * dfhdt;
      fh = Xup(k).transpose() * fh;
      k = model.parents[k];
      H(j, k) = S(j).transpose() * fh;
      H(k, j) = H(j, k);

      // Compute H_dot with time derivatives
      H_dot(j, k) = S(j).transpose() * dfhdt;
      H_dot(k, j) = H_dot(j, k);
    }
  }
}

void AghfPybindWrapper::CRBA_2D(const Eigen::Ref<VecX> xp1,
                                const Eigen::Ref<VecX> xp2,
                                Eigen::Ref<MatX> H,
                                Eigen::Ref<MatX> H_dot,
                                Eigen::Tensor<double, 3> &dH_dq,
                                Eigen::Tensor<double, 4> &ddH_ddq)
{
  Matrix6 XJ, dXJdq, ddXJddq;  // Derivatives of joint transforms

  // std::cout << "infunc1\n";
  for (size_t j = 0; j < model.nv; j++)
  {
    d_jcalc(XJ, dXJdq, ddXJddq, S(j), j_type(j), xp1(j));
    // std::cout << "infunc1a\n";
    Xup(j) = XJ * Xtree(j);
    // std::cout << "infunc1b\n";
    dXupdq(j) = dXJdq * Xtree(j);
    // std::cout << "infunc1c\n";
    ddXupddq(j) = ddXJddq * Xtree(j);
    // std::cout << "infunc1d\n";
  }
  // std::cout << "infunc2\n";
  // Set composite interia to be urdf inertia
  IC = I;

  // Resize the dICdq and ddICddq Arrays to have 'model.nv' elements
  dICdq.resize(model.nv);
  ddICddq.resize(model.nv);
  // std::cout << "infunc3\n";
  for (size_t j = 0; j < model.nv; j++)
  {
    dICdq(j) = Eigen::Tensor<double, 3>(6, 6, model.nv);
    ddICddq(j) = Eigen::Tensor<double, 4>(6, 6, model.nv, model.nv);
    dICdq(j).setZero();
    ddICddq(j).setZero();
  }
  // std::cout << "infunc4\n";
  // Initialize temporary matrices and tensors that will be overwritten during
  // recursion
  Eigen::Tensor<double, 2> dICdq_ii_jj_tens(6, 6);
  Eigen::MatrixXd dICdq_parent_ii_jj = Eigen::MatrixXd::Zero(6, 6);
  Eigen::Tensor<double, 2> ddICddq_ii_k1_k2_tens(6, 6);
  Eigen::MatrixXd ddICddq_parent_ii_k1_k2 = Eigen::MatrixXd::Zero(6, 6);

  // std::cout << "infunc5\n";
  // Calculate composite inertia and its derivatives recursively
  for (int ii = model.nv - 1; ii >= 0; ii--)
  {
    if (model.parents[ii] >= 0 && model.parents[ii] != ii)
    {
      IC(model.parents[ii]) += Xup(ii).transpose() * IC(ii) * Xup(ii);

      // Compute first derivative of composite inertia
      for (int jj = model.nv - 1; jj >= 0; jj--)
      {
        // convert necessary tensors to matrix for multiplication
        // line below equivalent to matlab dICdq(:,:,jj)
        dICdq_ii_jj_tens = dICdq(ii).chip<2>(jj);
        Eigen::Map<Eigen::MatrixXd> dICdq_ii_jj(dICdq_ii_jj_tens.data(), 6, 6);

        // Compute dICdq recursively
        if (ii == jj)
        {
          dICdq_parent_ii_jj = dXupdq(ii).transpose() * IC(ii) * Xup(ii) +
                               Xup(ii).transpose() * dICdq_ii_jj * Xup(ii) +
                               Xup(ii).transpose() * IC(ii) * dXupdq(ii);
        }
        else
        {
          dICdq_parent_ii_jj = Xup(ii).transpose() * dICdq_ii_jj * Xup(ii);
        }

        // Map matrix back to tensor for each links contribution to be added to
        // the derivative of composite inertia tensor
        Eigen::TensorMap<Eigen::Tensor<const double, 2>>
            dICdq_parent_ii_jj_tensor(dICdq_parent_ii_jj.data(), 6, 6);

        dICdq(model.parents[ii]).chip<2>(jj) += dICdq_parent_ii_jj_tensor;
      }

      /*#######################################################################*/
      // Compute second derivative of composite inertia
      for (int k1 = model.nv - 1; k1 >= 0; k1--)
      {
        for (int k2 = model.nv - 1; k2 >= k1; k2--)
        {
          // Convert indexed tensors to matrices for easy matrix multiplication
          // line below equivalent to matlab ddICddq(:,:,k1,k2)
          ddICddq_ii_k1_k2_tens = ddICddq(ii).chip<3>(k2).chip<2>(k1);
          Eigen::Map<Eigen::MatrixXd> ddICddq_ii_k1_k2(
              ddICddq_ii_k1_k2_tens.data(), 6, 6);

          // Compute ddICddq recursively
          if (k1 == k2)
          {
            if (k1 == ii)
            {
              dICdq_ii_jj_tens = dICdq(ii).chip<2>(k2);
              Eigen::Map<Eigen::MatrixXd> dICdq_ii_k2(
                  dICdq_ii_jj_tens.data(), 6, 6);

              ddICddq_parent_ii_k1_k2 =
                  ddXupddq(ii).transpose() * IC(ii) *
                      Xup(ii) +  // ddXupddq{i}'*IC{i}*Xup{i}
                  dXupdq(ii).transpose() * dICdq_ii_k2 *
                      Xup(ii) +  // dXupdq{i}'*dICdq{i}(:,:,k2)*Xup{i}
                  dXupdq(ii).transpose() * IC(ii) *
                      dXupdq(ii) +  // dXupdq{i}'*IC{i}*dXupdq{i}
                  dXupdq(ii).transpose() * dICdq_ii_k2 *
                      Xup(ii) +  // dXupdq{i}'*dICdq{i}(:,:,k1)*Xup{i} (since
                                 // k1=k2 just use k2 version)
                  Xup(ii).transpose() * ddICddq_ii_k1_k2 *
                      Xup(ii) +  // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                  Xup(ii).transpose() * dICdq_ii_k2 *
                      dXupdq(ii) +  // Xup{i}'*dICdq{i}(:,:,k1)*dXupdq{i} (since
                                    // k1=k2 just use k2 version)
                  dXupdq(ii).transpose() * IC(ii) *
                      dXupdq(ii) +  // dXupdq{i}'*IC{i}*dXupdq{i}
                  Xup(ii).transpose() * dICdq_ii_k2 *
                      dXupdq(ii) +  // Xup{i}'*dICdq{i}(:,:,k2)*dXupdq{i}
                  Xup(ii).transpose() * IC(ii) *
                      ddXupddq(ii);  // Xup{i}'*IC{i}*ddXupddq{i}
            }
            else
            {
              // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
              ddICddq_parent_ii_k1_k2 =
                  Xup(ii).transpose() * ddICddq_ii_k1_k2 * Xup(ii);
            }

            // Map matrix back to tensor for each links contribution to be added
            // to the double derivative of composite inertia tensor
            Eigen::TensorMap<Eigen::Tensor<const double, 2>>
                ddICddq_parent_ii_k1_k2_tensor(
                    ddICddq_parent_ii_k1_k2.data(), 6, 6);
            ddICddq(model.parents[ii]).chip<3>(k2).chip<2>(k1) +=
                ddICddq_parent_ii_k1_k2_tensor;
          }
          else
          {
            if (k1 == ii)
            {
              // Convert indexed tensors to matrices for easy matrix
              // multiplication
              dICdq_ii_jj_tens = dICdq(ii).chip<2>(k2);
              Eigen::Map<Eigen::MatrixXd> dICdq_ii_k2(
                  dICdq_ii_jj_tens.data(), 6, 6);

              ddICddq_parent_ii_k1_k2 =
                  dXupdq(ii).transpose() * dICdq_ii_k2 *
                      Xup(ii) +  // dXupdq{i}'*dICdq{i}(:,:,k2)*Xup{i}
                  Xup(ii).transpose() * ddICddq_ii_k1_k2 *
                      Xup(ii) +  // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                  Xup(ii).transpose() * dICdq_ii_k2 *
                      dXupdq(ii);  // Xup{i}'*dICdq{i}(:,:,k2)*dXupdq{i}
            }
            else
            {
              if (k2 == ii)
              {
                dICdq_ii_jj_tens = dICdq(ii).chip<2>(k1);
                Eigen::Map<Eigen::MatrixXd> dICdq_ii_k1(
                    dICdq_ii_jj_tens.data(), 6, 6);
                ddICddq_parent_ii_k1_k2 =
                    dXupdq(ii).transpose() * dICdq_ii_k1 *
                        Xup(ii) +  // dXupdq{i}'*dICdq{i}(:,:,k1)*Xup{i}
                    Xup(ii).transpose() * ddICddq_ii_k1_k2 *
                        Xup(ii) +  // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                    Xup(ii).transpose() * dICdq_ii_k1 *
                        dXupdq(ii);  // Xup{i}'*dICdq{i}(:,:,k1)*dXupdq{i}
              }
              else
              {
                ddICddq_parent_ii_k1_k2 =
                    Xup(ii).transpose() * ddICddq_ii_k1_k2 *
                    Xup(ii);  // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
              }

              // Map matrix back to tensor for each links contribution to be
              // added to the double derivative of composite inertia tensor
              Eigen::TensorMap<Eigen::Tensor<const double, 2>>
                  ddICddq_parent_ii_k1_k2_tensor(
                      ddICddq_parent_ii_k1_k2.data(), 6, 6);
              ddICddq(model.parents[ii]).chip<3>(k2).chip<2>(k1) +=
                  ddICddq_parent_ii_k1_k2_tensor;

              // Since the tensor is symmetric assign the values to the other
              // side
              ddICddq(model.parents[ii]).chip<3>(k1).chip<2>(k2) =
                  ddICddq(model.parents[ii]).chip<3>(k2).chip<2>(k1);
            }
          }
        }
      }
    }
  }

  // std::cout << "infunc6\n";

  // Initialize matrices and tensors to be used in the next stage
  Eigen::MatrixXd dfhdq = Eigen::MatrixXd::Zero(6, model.nv);
  Eigen::Tensor<double, 3> ddfhddq(6, model.nv, model.nv);
  Eigen::Tensor<double, 2> dfhdq_tensor(6, model.nv);
  dfhdq_tensor.setZero();
  ddfhddq.setZero();

  // initialize temporary objects for subsequent use
  Eigen::Tensor<double, 1> ddfhddq_ii_k1_k2_tensor(6);

  /*Recursively calculate spatial forces and compute the mass matrix and its
   * derivatives*/
  for (size_t ii = 0; ii < model.nv; ii++)
  {
    // Recursively calculate spatial forces and compute the diagonal terms of
    // the mass matrix and its derivatives
    Vector6 fh = IC(ii) * S(ii);
    H(ii, ii) = S(ii).transpose() * fh;

    // Define the contraction mapping.
    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {
        Eigen::IndexPair<int>(1, 0)};

    // convert S(ii) to a 1D tensor for contraction
    Eigen::TensorMap<Eigen::Tensor<double, 1>> S_ii_tensor(S(ii).data(), 6);

    dfhdq_tensor = dICdq(ii).contract(S_ii_tensor, contract_dims);
    Eigen::Map<Eigen::MatrixXd> dfhdq(dfhdq_tensor.data(), 6, model.nv);

    ddfhddq = ddICddq(ii).contract(S_ii_tensor, contract_dims);

    // Populate diagonal terms of the mass matrix first derivative
    for (int k = 0; k < model.nv; k++)
    {
      dH_dq(ii, ii, k) = S(ii).transpose() * dfhdq.col(k);
    }

    // Populate diagonal terms of the mass matrix second derivative
    for (int k1 = 0; k1 < model.nv; k1++)
    {
      for (int k2 = 0; k2 <= k1; k2++)
      {
        ddfhddq_ii_k1_k2_tensor = ddfhddq.chip<2>(k2).chip<1>(k1);
        Eigen::Map<Eigen::VectorXd> ddfhddq_ii_k1_k2(
            ddfhddq_ii_k1_k2_tensor.data(), 6);
        ddH_ddq(ii, ii, k1, k2) = S(ii).transpose() * ddfhddq_ii_k1_k2;

        if (k1 != k2)
        {
          ddH_ddq(ii, ii, k2, k1) = ddH_ddq(ii, ii, k1, k2);
        }
      }
    }

    int jj = ii;

    while (model.parents[jj] >= 0 && model.parents[jj] != jj)
    {
      // Backwards pass to recursively calculate spatial forces for the
      // off-diagonal terms of the mass matrix and its derivatives
      for (int k1 = model.nv - 1; k1 >= 0; k1--)
      {
        for (int k2 = model.nv - 1; k2 >= k1; k2--)
        {
          ddfhddq_ii_k1_k2_tensor = ddfhddq.chip<2>(k2).chip<1>(k1);
          Eigen::Map<Eigen::VectorXd> ddfhddq_ii_k1_k2(
              ddfhddq_ii_k1_k2_tensor.data(), 6);

          // Compute ddfhddq recursively
          if (k1 == k2)
          {
            if (k1 == jj)
            {
              ddfhddq_ii_k1_k2 =
                  ddXupddq(jj).transpose() * fh +  // ddXupddq{j}' * fh
                  dXupdq(jj).transpose() *
                      dfhdq.col(k2) +  // dXupdq{j}' * dfhdq(:,k2)
                  dXupdq(jj).transpose() *
                      dfhdq.col(k1) +  // dXupdq{j}' * dfhdq(:,k2)
                  Xup(jj).transpose() *
                      ddfhddq_ii_k1_k2;  // Xup{j}' * ddfhddq(:,k1,k2)
            }
            else
            {
              ddfhddq_ii_k1_k2 =
                  Xup(jj).transpose() *
                  ddfhddq_ii_k1_k2;  // Xup{j}' * ddfhddq(:,k1,k2)
            }

            // Map matrix back to tensor for each links contribution to be added
            // to the double derivative of spatial force
            Eigen::TensorMap<Eigen::Tensor<const double, 1>>
                ddfhddq_ii_k1_k2_tensor(ddfhddq_ii_k1_k2.data(), 6);
            ddfhddq.chip<2>(k2).chip<1>(k1) = ddfhddq_ii_k1_k2_tensor;
          }
          else
          {
            if (k1 == jj)
            {
              ddfhddq_ii_k1_k2 =
                  dXupdq(jj).transpose() *
                      dfhdq.col(k2) +  // dXupdq{j}' * dfhdq(:,k2)
                  Xup(jj).transpose() *
                      ddfhddq_ii_k1_k2;  // Xup{j}' * ddfhddq(:,k1,k2)
            }
            else
            {
              if (k2 == jj)
              {
                ddfhddq_ii_k1_k2 =
                    dXupdq(jj).transpose() *
                        dfhdq.col(k1) +  // dXupdq{j}' * dfhdq(:,k1)
                    Xup(jj).transpose() *
                        ddfhddq_ii_k1_k2;  // Xup{j}' * ddfhddq(:,k1,k2)
              }
              else
              {
                ddfhddq_ii_k1_k2 =
                    Xup(jj).transpose() *
                    ddfhddq_ii_k1_k2;  // Xup{j}' * ddfhddq(:,k1,k2)
              }

              // Map matrix back to tensor for each links contribution to be
              // added to the double derivative of spatial force
              Eigen::TensorMap<Eigen::Tensor<const double, 1>>
                  ddfhddq_ii_k1_k2_tensor(ddfhddq_ii_k1_k2.data(), 6);
              ddfhddq.chip<2>(k2).chip<1>(k1) = ddfhddq_ii_k1_k2_tensor;

              // Since the tensor is symmetric assign the values to the other
              // side
              ddfhddq.chip<2>(k1).chip<1>(k2) = ddfhddq.chip<2>(k2).chip<1>(k1);
            }
          }
        }
      }

      for (int k = 0; k < model.nv; k++)
      {
        if (k == jj)
        {
          dfhdq.col(k) =
              dXupdq(jj).transpose() * fh + Xup(jj).transpose() * dfhdq.col(k);
        }
        else
        {
          dfhdq.col(k) = Xup(jj).transpose() * dfhdq.col(k);
        }
      }

      fh = Xup(jj).transpose() * fh;
      jj = model.parents[jj];

      // Compute mass matrix off diagonal terms
      H(jj, ii) = S(jj).transpose() * fh;
      H(ii, jj) = H(jj, ii);

      // Compute derivative of mass matrix off-diagonal terms
      for (int k = 0; k < model.nv; k++)
      {
        dH_dq(ii, jj, k) = S(jj).transpose() * dfhdq.col(k);
        dH_dq(jj, ii, k) = dH_dq(ii, jj, k);
      }

      // Populate off-diagonal terms of the mass matrix double derivative
      for (int k1 = 0; k1 < model.nv; k1++)
      {
        for (int k2 = 0; k2 <= k1; k2++)
        {
          ddfhddq_ii_k1_k2_tensor = ddfhddq.chip<2>(k2).chip<1>(k1);
          Eigen::Map<Eigen::VectorXd> ddfhddq_ii_k1_k2(
              ddfhddq_ii_k1_k2_tensor.data(), 6);

          ddH_ddq(ii, jj, k1, k2) = S(ii).transpose() * ddfhddq_ii_k1_k2;
          ddH_ddq(jj, ii, k1, k2) = ddH_ddq(ii, jj, k1, k2);

          if (k1 != k2)
          {
            ddH_ddq(ii, jj, k2, k1) = ddH_ddq(ii, jj, k1, k2);
            ddH_ddq(jj, ii, k2, k1) = ddH_ddq(jj, ii, k1, k2);
          }
        }
      }
    }
  }

  // Get H_dot
  H_dot = MatX::Zero(model.nv, model.nv);
  Eigen::Tensor<double, 2> dH_dq_ii_tensor(model.nv, model.nv);
  for (int ii = 0; ii < model.nv; ii++)
  {
    dH_dq_ii_tensor = dH_dq.chip<2>(ii);
    Eigen::Map<Eigen::MatrixXd> dH_dq_ii(
        dH_dq_ii_tensor.data(), model.nv, model.nv);
    H_dot += dH_dq_ii * xp2(ii);
  }
}

void AghfPybindWrapper::ABA_2D(Eigen::Ref<MatX> dFD_dq,
                               Eigen::Ref<MatX> dFD_dv,
                               Eigen::Ref<MatX> H_inv,
                               Eigen::Tensor<double, 3> &ddID_ddq,
                               Eigen::Tensor<double, 3> &ddID_ddv,
                               Eigen::Tensor<double, 3> &ddID_dqdv,
                               Eigen::Tensor<double, 3> &dH_dq,
                               Eigen::Tensor<double, 3> &ddFD_ddq,
                               Eigen::Tensor<double, 3> &ddFD_ddv,
                               Eigen::Tensor<double, 3> &ddFD_dqdv,
                               Eigen::Tensor<double, 3> &ddFD_dudq)
{
  // Adapted from code implementation of Second order derivatives of FD
  // (https://arxiv.org/abs/2302.06001)

  Eigen::Tensor<double, 3> prodq(model.nv, model.nv, model.nv);
  Eigen::Tensor<double, 3> prodv(model.nv, model.nv, model.nv);
  Eigen::Tensor<double, 3> prodqdd(model.nv, model.nv, model.nv);

  Eigen::MatrixXd mat_out(Eigen::MatrixXd::Zero(model.nv, model.nv));
  // Some temp variables here

  Eigen::VectorXd vec1(model.nv);
  Eigen::VectorXd vec2(model.nv);

  Eigen::MatrixXd mat1(model.nv, model.nv);
  Eigen::MatrixXd mat2(model.nv, model.nv);
  Eigen::MatrixXd mat3(model.nv, model.nv);
  Eigen::MatrixXd mat4(model.nv, model.nv);

  Eigen::MatrixXd term_in(model.nv, 4 * model.nv * model.nv);   // For DMM
  Eigen::MatrixXd term_out(model.nv, 4 * model.nv * model.nv);  // For DMM
  Eigen::MatrixXd mat_in_id_fo_aza(model.nv, 3 * model.nv);

  //--- For models N<30------------------//
  // Inner term Compute using DTM (or DMM)
  if (model.nv <= 30)
  {
    for (int u = 0; u < model.nv; u++)
    {
      pino::get_mat_from_tens3_v1(dH_dq, mat1, model.nv, u);
      for (int w = 0; w < model.nv; w++)
      {
        pino::get_mat_from_tens3_v1(dH_dq, mat2, model.nv, w);
        vec1 = mat1 * dFD_dq.col(w);
        vec2 = mat2 * dFD_dv.col(u);
        pino::hess_assign(prodq, vec1, 0, u, w, 1,
                          model.nv);  // slicing a vector in
        pino::hess_assign(prodv, vec2, 0, w, u, 1,
                          model.nv);  // slicing a vector in
      }
      mat3.noalias() = mat1 * H_inv;
      pino::hess_assign_fd2(prodqdd, mat3, model.nv, u);
    }
  }

  //--- For models N>30------------------//// Used for ATLAS and talos_full_v2
  // Inner term Compute using IDFOZA
  // else {
  //     mat_in_id_fo_aza << dFD_dq, dFD_dv, H_inv; // concatenating FO partial
  //     of FD wrt xp1 and qdot for (int ii = 0; ii < 3 * model.nv; ii++) {
  //         pino::computeID_FO_AZA(model, data, xp1, xp2,
  //         mat_in_id_fo_aza.col(ii), mat_out); if (ii < model.nv) {
  //             pino::hess_assign_fd_v1(prodq, mat_out, model.nv, ii);
  //         } else if (ii >= model.nv && ii < 2 * model.nv) {
  //             pino::hess_assign_fd_v1(prodv, mat_out, model.nv, ii -
  //             model.nv);
  //         } else {
  //             pino::hess_assign_fd_v1(prodqdd, mat_out, model.nv, ii - 2 *
  //             model.nv);
  //         }
  //     }
  // }

  // Inner term addition using single loop - overall cheaper than double loop
  // inner-term add
  for (int u = 0; u < model.nv; u++)
  {
    pino::get_mat_from_tens3_v1(ddID_ddq, mat1, model.nv, u);
    pino::get_mat_from_tens2(prodq, mat2, model.nv, u);
    pino::get_mat_from_tens3_v1(prodq, mat3, model.nv, u);
    mat1 += mat2 + mat3;

    term_in.middleCols(4 * u * model.nv, model.nv) = mat1;
    // partial w.r.t xp2
    pino::get_mat_from_tens3_v1(ddID_ddv, mat2, model.nv, u);
    term_in.middleCols((4 * u + 1) * model.nv, model.nv) = mat2;
    // partial w.r.t xp1/xp2
    pino::get_mat_from_tens3_v1(ddID_dqdv, mat3, model.nv, u);
    pino::get_mat_from_tens3_v1(prodv, mat2, model.nv, u);
    mat3 += mat2;
    term_in.middleCols((4 * u + 2) * model.nv, model.nv) = mat3;
    // partial w.r.t u/xp1
    pino::get_mat_from_tens2(prodqdd, mat1, model.nv, u);
    term_in.middleCols((4 * u + 3) * model.nv, model.nv) = mat1;
  }
  // outer term compute using DTM
  term_out = -H_inv * term_in;  // DMM here with -H_inv

  // final assign using double loop - overall cheaper than single loop assign
  for (int u = 0; u < model.nv; u++)
  {
    for (int w = 0; w < model.nv; w++)
    {
      pino::hess_assign(
          ddFD_ddq, term_out.col(4 * u * model.nv + w), 0, w, u, 1, model.nv);
      pino::hess_assign(ddFD_ddv, term_out.col((4 * u + 1) * model.nv + w), 0,
                        w, u, 1, model.nv);
      pino::hess_assign(ddFD_dqdv, term_out.col((4 * u + 2) * model.nv + w), 0,
                        w, u, 1, model.nv);
      pino::hess_assign(ddFD_dudq, term_out.col((4 * u + 3) * model.nv + w), 0,
                        w, u, 1, model.nv);
    }
  }
}

void AghfPybindWrapper::get_HTH_terms(Eigen::Ref<MatX> H,
                                      Eigen::Ref<MatX> H_inv,
                                      Eigen::Tensor<double, 3> &dHinv_dq,
                                      Eigen::Ref<MatX> HTH,
                                      Eigen::Ref<MatX> HinvTHinv,
                                      Eigen::Tensor<double, 3> &HinvTHinv_dxp1)
{
  HTH = H.transpose() * H;
  HinvTHinv = H_inv.transpose() * H_inv;

  HinvTHinv_dxp1 = TensorMatrixMult_3Dwith2D(H_inv, dHinv_dq, 1, 0) +
                   TensorMatrixMult_2Dwith3D(H_inv, dHinv_dq, 0, 1);
}

void AghfPybindWrapper::get_Hdot_D(
    Eigen::Ref<VecX> xdp1,
    Eigen::Tensor<double, 4> &ddH_ddq,
    Eigen::Ref<VecX> xdp2_p_FD,
    Eigen::array<Eigen::IndexPair<int>, 1> &contract_dims,
    Eigen::Tensor<double, 3> &dHdot_dq,
    Eigen::Tensor<double, 3> &ddH_ddxp1_xdp2_p_FD)
{
  // initialize temporary objects for subsequent use
  Eigen::Tensor<double, 2> ddH_ddq_slice1(model.nv, model.nv);
  Eigen::Tensor<double, 2> ddH_ddq_slice2(model.nv, model.nv);

  // convert xdp1 to a 1D tensor for contraction
  Eigen::TensorMap<Eigen::Tensor<double, 1>> xdp1_tensor(xdp1.data(), model.nv);
  Eigen::TensorMap<Eigen::Tensor<double, 1>> xdp2_p_FD_tensor(
      xdp2_p_FD.data(), model.nv);

  // Compute dHdot_dq
  for (int u = 0; u < model.nv; u++)
  {
    for (int w = 0; w < model.nv; w++)
    {
      // For H_dot computation
      ddH_ddq_slice1 = ddH_ddq.chip<3>(u).chip<1>(w);
      dHdot_dq.chip<2>(u).chip<1>(w) =
          ddH_ddq_slice1.contract(xdp1_tensor, contract_dims);

      // For ddH_ddxp1_xdp2_p_FD computation
      ddH_ddq_slice2 = ddH_ddq.chip<3>(w).chip<2>(u);
      ddH_ddxp1_xdp2_p_FD.chip<2>(w).chip<1>(u) =
          ddH_ddq_slice2.contract(xdp2_p_FD_tensor, contract_dims);
    }
  }
}

void AghfPybindWrapper::get_Cdot_D(Eigen::Ref<VecX> xdp1,
                                   Eigen::Ref<VecX> xdp2,
                                   Eigen::Tensor<double, 3> &ddC_ddq,
                                   Eigen::Tensor<double, 3> &ddC_ddv,
                                   Eigen::Tensor<double, 3> &ddC_dqdv,
                                   Eigen::Tensor<double, 3> &ddC_dvdq,
                                   Eigen::Ref<MatX> dCdot_dxp1,
                                   Eigen::Ref<MatX> dCdot_dxp2)
{
  dCdot_dxp1 = TensorVectorMult_3Dwith1D(xdp1, ddC_ddq, 1) +
               TensorVectorMult_3Dwith1D(xdp2, ddC_dvdq, 1);

  dCdot_dxp2 = TensorVectorMult_3Dwith1D(xdp1, ddC_dqdv, 1) +
               TensorVectorMult_3Dwith1D(xdp2, ddC_ddv, 1);
}

void AghfPybindWrapper::create_composite_ALM_constraints() {
    alm_composite_penalty = std::make_unique<ActivatedAugmentedLagrangianComposite>(model, data);
    use_ALM_constraints = true;
    std::cout << "Created composite ALM constraint system" << std::endl;
}

// void AghfPybindWrapper::add_DF_constraints_to_composite(
//   const double k_cons
// ){
//   if (!alm_composite_penalty){
//     throw std::runtime_error("Create the penalty object first!")
//   }


// }


void AghfPybindWrapper::add_input_constraints_to_composite(
    const Eigen::Ref<VecX> u_lower, const Eigen::Ref<VecX> u_upper,
    const double c_cons, const double k_cons) {
    
    if (!alm_composite_penalty) {
        throw std::runtime_error("Must call create_composite_ALM_constraints() first!");
    }
    
    alm_composite_penalty->add_input_constraints(u_lower, u_upper, c_cons, k_cons);
    
    // Update the main ALM penalty pointer to use composite
    alm_penalty = alm_composite_penalty.get();

    for (int i = 0; i < model.nv; i++) {
        // Lower bound constraints
        lower_diff_input_ineq_cons_vec.push_back(
            std::make_unique<LowerDifferenceInequalityConstraint>(u_lower(i)));
        
        // Upper bound constraints  
        upper_diff_input_ineq_cons_vec.push_back(
            std::make_unique<UpperDifferenceInequalityConstraint>(u_upper(i)));
    }
    
    std::cout << "Added input constraints to composite ALM" << std::endl;
  }

void AghfPybindWrapper::add_state_constraints_to_composite(
    const Eigen::Ref<VecX> x_lower, const Eigen::Ref<VecX> x_upper,
    const double c_cons, const double k_cons) {
    
    if (!alm_composite_penalty) {
        throw std::runtime_error("Must call create_composite_ALM_constraints() first!");
    }
    
    alm_composite_penalty->add_state_constraints(x_lower, x_upper, c_cons, k_cons);
    
    // Update the main ALM penalty pointer to use composite
    alm_penalty = alm_composite_penalty.get();
    for (int i = 0; i < x_lower.size(); i++) {  // 2*model.nv states
        lower_diff_ineq_cons_vec.push_back(
            std::make_unique<LowerDifferenceInequalityConstraint>(x_lower(i)));
        
        upper_diff_ineq_cons_vec.push_back(
            std::make_unique<UpperDifferenceInequalityConstraint>(x_upper(i)));
    }
    std::cout << "Added state constraints to composite ALM" << std::endl;
}
void AghfPybindWrapper::add_obstacle_constraints_to_composite(
    const py::array_t<double> obstacles_info,
    const double c_cons, const double k_cons) {
    
    if (!alm_composite_penalty) {
        throw std::runtime_error("Must call create_composite_ALM_constraints() first!");
    }
    
    // Convert Python array to Eigen matrix (same logic as existing obstacle methods)
    py::buffer_info info = obstacles_info.request();
    
    if (info.ndim != 2) {
        throw std::invalid_argument("obstacles_info has wrong dimensions!");
    }
    if (info.shape[1] != 4) {
        throw std::invalid_argument("obstacles_info must have 4 columns!");
    }
    
    MatX obstacles_matrix = MatX::Map((double *)info.ptr, info.shape[0], info.shape[1]);
    
    alm_composite_penalty->add_obstacle_constraints(obstacles_matrix, c_cons, k_cons);
    
    // Update the main ALM penalty pointer to use composite
    alm_penalty = alm_composite_penalty.get();
    // NEW: Also populate sphere_ineq_cons_vec for constraint checker
    for (int i = 0; i < obstacles_matrix.rows(); i++) {
        Vec3 center = obstacles_matrix.block(i, 0, 1, 3).transpose();
        double radius = obstacles_matrix(i, 3);
        
        sphere_ineq_cons_vec.push_back(
            std::make_unique<SphereInequalityConstraint>(model, radius, center));
    }
    
    std::cout << "Added obstacle constraints to composite ALM" << std::endl;
}

void AghfPybindWrapper::add_dynamic_feasibility_constraints_to_composite(
    const double k_cons) {
    
    if (!alm_composite_penalty) {
        throw std::runtime_error("Must call create_composite_ALM_constraints() first!");
    }
    
    alm_composite_penalty->add_dynamic_feasibility_constraints(k_cons, scaling);
    
    // Update the main ALM penalty pointer to use composite
    alm_penalty = alm_composite_penalty.get();
    
    std::cout << "Added dynamic feasibility constraints to composite ALM" << std::endl;
}

void AghfPybindWrapper::add_box_constraints_to_composite(
    const std::vector<Vec3> &box_center_mat_inp,
    const std::vector<Vec3> &box_orientation_mat_inp, 
    const std::vector<Vec3> &box_size_inp,
    const std::vector<double> &joint_sphere_radius_vec_inp,
    const double c_cons, const double k_cons){
    
    if (!alm_composite_penalty) {
        throw std::runtime_error("Must call create_composite_ALM_constraints() first!");
    }

   if (box_center_mat_inp.size() != box_orientation_mat_inp.size() ||
        box_center_mat_inp.size() != box_size_inp.size()) {
        throw std::invalid_argument(
            "Input vectors (box_center_mat_inp, box_orientation_mat_inp, "
            "box_size_inp) must have the same size.");
    } 
    if (joint_sphere_radius_vec_inp.size() != model.nv) {
        throw std::invalid_argument(
            "The size of joint_sphere_radius_vec_inp must match model.nv.");
    }
    // Pass to composite penalty
    alm_composite_penalty->add_box_constraints(
        box_center_mat_inp, box_orientation_mat_inp, box_size_inp,
        joint_sphere_radius_vec_inp, c_cons, k_cons);

    // Update main penalty pointer
    alm_penalty = alm_composite_penalty.get();
    joint_sphere_radius_vec = joint_sphere_radius_vec_inp;
    for (int i = 0; i < box_center_mat_inp.size(); i++) {
        const Vec3& rpy = box_orientation_mat_inp[i];
        Mat3 R = (Eigen::AngleAxisd(rpy[2], Vec3::UnitZ()) *
                  Eigen::AngleAxisd(rpy[1], Vec3::UnitY()) *
                  Eigen::AngleAxisd(rpy[0], Vec3::UnitX())).matrix();
        
        box_ineq_cons_vec.push_back(
            std::make_unique<BoxInequalityConstraint>(model, box_center_mat_inp[i], R, box_size_inp[i]));
    }
    std::cout << "Added box constraints to composite ALM" << std::endl;

}

int AghfPybindWrapper::get_composite_constraint_count() {
    if (!alm_composite_penalty) {
        return 0;
    }
    //
    return alm_composite_penalty->get_total_constraints();
}
void AghfPybindWrapper::set_activated_obstacles_ALM(
  const py::array_t<double> obstaclesInfo_inp,
  const double c_cons_inp,
  const double k_cons_inp
)
{
  //Run a few checks
  py::buffer_info info = obstaclesInfo_inp.request();

  if (info.ndim != 2) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    if (info.shape[1] != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
    }

  MatX obstaclesInfo = MatX::Map((double *)info.ptr, info.shape[0], info.shape[1]);
  alm_sphere_penalty = std::make_unique<ActivatedAugmentedLagrangianSphereAvoidancePenalty>(
        model, data, k_cons_inp, c_cons_inp, obstaclesInfo);


  
  use_ALM_constraints = true;

  std::cout << "ALM Obstacles Info:" << std::endl;
  std::cout << obstaclesInfo << std::endl;
}

void AghfPybindWrapper::set_activated_state_limits_ALM(
    const Eigen::Ref<VecX> stateLimitsLower_inp,
    const Eigen::Ref<VecX> stateLimitsUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp)
{
    if (stateLimitsLower_inp.size() != 2 * model.nv || 
        stateLimitsUpper_inp.size() != 2 * model.nv) {
        throw std::invalid_argument("State limits have wrong dimensions for the Augmented Lagrangian.");
    }
    
    alm_state_penalty = std::make_unique<ActivatedAugmentedLagrangianStateConstraints>(
        model, data, stateLimitsLower_inp, stateLimitsUpper_inp, 
        c_cons_inp, k_cons_inp);
    
    use_ALM_constraints = true;
    
    std::cout << "ALM State Limits:" << std::endl;
    std::cout << "Lower: " << stateLimitsLower_inp.transpose() << std::endl;
    std::cout << "Upper: " << stateLimitsUpper_inp.transpose() << std::endl;
}

void AghfPybindWrapper::set_activated_input_limits_ALM(
  const Eigen::Ref<VecX> inputLimitsLower_inp,
  const Eigen::Ref<VecX> inputLimitsUpper_inp,
  const double c_cons_inp,
  const double k_cons_inp)
{
  if (inputLimitsLower_inp.size() != model.nv || inputLimitsUpper_inp.size() != model.nv ){
    throw std::invalid_argument("Input limits have wrong dimensions for the Augmented Lagrangian.");
  }
  alm_input_penalty = std::make_unique<ActivatedAugmentedLagrangianInputPenalty>(
        model, data, inputLimitsLower_inp, inputLimitsUpper_inp, 
        c_cons_inp, k_cons_inp);
    
    
    
  use_ALM_constraints = true;


}
AghfPybindWrapper::VecX AghfPybindWrapper::what_ceq(const VecX& x, 
    const VecX& xd, 
    const VecX& mu){



    const VecX& q = x.head(model.nv);
    const VecX& v = x.tail(model.nv);
    const VecX& q_dot = xd.head(model.nv);
    const VecX& a = xd.tail(model.nv);
    
    // Compute H (mass matrix) and C (nonlinear effects)
    pino::crba(model, data, q);
    data.M.triangularView<Eigen::StrictlyLower>() = 
        data.M.transpose().triangularView<Eigen::StrictlyLower>();
    MatX H = data.M;
    
    pino::nonLinearEffects(model, data, q, v);
    VecX C = data.nle;
    
    // FD_0 = -H^(-1) * C
    VecX FD_0 = -H.inverse() * C;
    
    // Fd = [scaling * v; FD_0]
    // xd = [q̇; a]
    // ceq = Fc_dag * (xd - Fd) = [I, 0] * ([q̇; a] - [scaling*v; FD_0])
    //     = q̇ - scaling*v
    VecX ceq = q_dot - scaling * v;
    
    // L_dyn = 2*k_cons * μᵀ * ceq
    //std::cout << " c_eq is"<<ceq<< std::endl;
    return ceq;
    }
// *****************
void AghfPybindWrapper::compute_AGHF_RHS_ALM(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const Eigen::Ref<MatX> mu,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS_x,
    Eigen::Ref<MatX> AGHF_RHS_mu)
{
  //Checks
  if(x.rows() != num_samples || x.cols() != 2*model.nv){
    throw std::invalid_argument("x has wrong dimensions!");
  }
  // if (mu.rows() != num_samples || mu.cols() != 2 * model.nv) {
  //   throw std::invalid_argument("mu has wrong dimensions!");
  // }
  //TO-DO, more robust dimension checking
//   if (mu.cols() < 1 || mu.cols() > 10 * model.nv) {  // Reasonable bounds
//     std::cout << "mu.cols() = " << mu.cols() << ", seems unreasonable for model.nv = " << model.nv << std::endl;
//     throw std::invalid_argument("mu has unexpected number of constraints!");
// }
  if (!use_ALM_constraints) {
    throw std::invalid_argument("ALM constraints not initialized!");
  }
  const bool has_mu = (mu.rows() > 0 && mu.cols() >0);
  

  // temporarily skip endpoint penalties
  //#pragma omp parallel for //this is kinda unsafe
  for(size_t i=0; i<num_samples; i++){
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);
    d_penalty_dx.setZero();           // Clear member variable
    d_dt_d_penalty_dxd.setZero();

    //VecX mu_i = mu.row(i);  //mutliplier at the ith sample
    
    // Compute dynamics terms (SAME as original)
    CRBA_D(xp1, xdp1);
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;
    pino::computeRNEADerivatives(model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;
    
    pino::computeABADerivatives(model, data, xp1, xp2, zero_vec, dFD_dq, dFD_dv, H_inv); // 
    FD_0 = data.ddq;


    // Set dynamics data for dynamic feasibility constraints- cache once per sample and reuse....
    if (alm_composite_penalty) {
    alm_composite_penalty->set_dynamics_data_for_feasibility(dFD_dq, dFD_dv, FD_0);
    //alm_composite_penalty->set_xdd_for_feasibility(xdd.row(i));
    }
    // Compute Omega terms (SAME as original)
    HTH = H.transpose() * H;
    HinvTHinv = H_inv.transpose() * H_inv;
    G_inv.bottomRightCorner(model.nv, model.nv) = HinvTHinv;
    
    Omega_1.head(model.nv) = 2 * (xddp1 - xdp2 * scaling); // TIME DERIVATIVE OVER HERE!
    Omega_1.tail(model.nv) = 2 * HinvTHinv * 
        (H_dot * H * xdp2 + H.transpose() * H_dot * xdp2 + HTH * xddp2 + 
          (scaling) * (H_dot * C + H.transpose() * C_dot));
    
    Omega_2.head(model.nv) = -2 * k_inv_diag * dFD_dq.transpose() * 
        (H * C + (1 / scaling) * HTH * xdp2);
    Omega_2.tail(model.nv) = -2 * (pow(scaling, 2)) * HinvTHinv * 
        dFD_dv.transpose() * (H * C + (1 / scaling) * HTH * xdp2);
    
    Omega_3.tail(model.nv) = 2 * k * (pow(scaling, 4)) * HinvTHinv * 
        ((1 / scaling) * xdp1 - xp2); // BASIC EQUALITY CONSTRAINT
    
    model.gravity.setZero();
    pino::computeRNEADerivatives(model, data, xp1, zero_vec, 
        (1 / scaling) * xdp2 - FD_0, dID_dq, dID_dv, dID_da);
    Omega_4.head(model.nv) = k_inv_diag * (2 * dID_dq.transpose() * 
        (H * ((1 / scaling) * xdp2 - FD_0)));
    model.gravity.linear()(2) = -9.81;

    //Addition-Compute ALM Penalties
    // if (has_mu){
    // std::pair<VecX, VecX> alm_derivatives = 
    //         alm_penalty->compute_derivatives_with_multipliers(
    //             x.row(i), xd.row(i), xdd.row(i), mu.row(i),
    //             H, H_dot, C_dot);

    

    // VecX d_penalty_dx = alm_derivatives.first;
    // VecX d_dt_d_penalty_dxd = alm_derivatives.second;
    // }
    if (has_mu){
    std::pair<VecX, VecX> alm_derivatives = 
            alm_penalty->compute_derivatives_with_multipliers(
                x.row(i), xd.row(i), xdd.row(i), mu.row(i),
                H, H_dot, C_dot);
      
    

     d_penalty_dx = alm_derivatives.first;
     d_dt_d_penalty_dxd = alm_derivatives.second;
            }
    // VecX d_penalty_dx = VecX::Zero(2 * model.nv);
    // VecX d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);
    // std::cout << "Phase 2" << std::endl;
    // std::cout << "d_penalty_dx" << d_penalty_dx << std::endl;
    // std::cout << "d_dt_d_penalty_dxd" << d_dt_d_penalty_dxd << std::endl;
    // //RHS_DYNA = (Omega_1 - (Omega_2 - Omega_3 + Omega_4))
    // std::cout << "The dynamics term on the RHS:" << (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) << std::endl;

    // Assemble trajectory RHS
    AGHF_RHS_x.row(i) = (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
                            G_inv * (d_dt_d_penalty_dxd - d_penalty_dx);
    // AGHF_RHS_x.row(i) = (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
    //                          (d_dt_d_penalty_dxd - d_penalty_dx);

    
    // AGHF_RHS_x.row(i) = G*(Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
    //                          (d_dt_d_penalty_dxd - d_penalty_dx);<---better?
    //AGHF_RHS_x.row(i) = (Omega_1 - (Omega_2 - Omega_3 + Omega_4));
    //AGHF_RHS_x.row(i) = (Omega_1 - (Omega_2 - Omega_3 + Omega_4));
    //AGHF_RHS_x.row(i) = VecX::Zero(2 * model.nv);
    //Compute multiplier RHS
    //AGHF_RHS_mu.row(i) = compute_ALM_multiplier_rhs(x.row(i), xd.row(i), mu_i);
    if (has_mu){
    AGHF_RHS_mu.row(i) = alm_penalty->compute_multiplier_rhs(
        x.row(i), xd.row(i), mu.row(i));
    }
    //AGHF_RHS_mu.row(i) = VecX::Zero(2 * model.nv);

    // AGHF_RHS_mu.row(i) = alm_penalty->compute_multiplier_rhs(
    //     x.row(i), xd.row(i), mu.row(i));


  }


}
// *****************

void AghfPybindWrapper::set_n_interpolation(size_t n_interp){

    n_interpolation = n_interp;
    std::cout << "Set n_interpolation = " << n_interpolation << std::endl;
}
void AghfPybindWrapper::compute_AGHF_RHS_ALM_Interpolation(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const Eigen::Ref<MatX> mu_interp,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS_x,
    Eigen::Ref<MatX> AGHF_RHS_mu_interp)
{
  //=== STEP 1: Build X_mat (same as barrier method) ===
  x0 = x0_x0d_x0dd.row(0);
  xf = xf_xfd_xfdd.row(0);
  X_mat.resize(num_samples + 2, 2 * model.nv);
  X_mat.row(0) = xf;
  X_mat.block(1, 0, num_samples, 2 * model.nv) = x;
  X_mat.row(num_samples + 1) = x0;




  //=== STEP 2: Compute Chebyshev nodes and barycentric weights (same) ===
  VecX cheb_points(num_samples + 2);
  for (int j = 0; j <= num_samples + 1; ++j) {
    cheb_points(j) = std::cos(M_PI * j / (num_samples + 1));
  }

  VecX lambda(num_samples + 2);
  for (int j = 0; j <= num_samples + 1; ++j) {
    double prod = 1.0;
    for (int kk = 0; kk <= num_samples + 1; ++kk) {
      if (kk == j) continue;
      prod /= (cheb_points(j) - cheb_points(kk));
    }
    lambda(j) = prod;
  }

  //=== STEP 3: Interpolate states (same) ===
  MatX X_interp(n_interpolation, 2 * model.nv);
  X_interp.setZero();
  MatX Xd_interp(n_interpolation, 2 * model.nv);
  Xd_interp.setZero();
  MatX dX_coef(num_samples + 2, n_interpolation);
  dX_coef.setZero();
  MatX dXd_coef(num_samples + 2, n_interpolation);
  dXd_coef.setZero();

  // Barycentric interpolation loop (EXACT SAME AS BARRIER METHOD)
  for (size_t ii = 0; ii < n_interpolation; ++ii) {
    const double t_i = (2.0 * (ii + 1) - n_interpolation - 1.0) / (n_interpolation + 1.0);

    VecX delta(num_samples + 2);
    for(int j = 0; j < num_samples + 2; ++j) {
      delta(j) = t_i - cheb_points(j);
    }

    int k_eq = -1;
    for (int k = 0; k < num_samples + 2; ++k) {
      if (std::abs(delta(k)) < 1e-12) { k_eq = k; break; }
    }

    if (k_eq >= 0) {
      // Exact node case
      X_interp.row(ii) = X_mat.row(k_eq);

      Eigen::RowVectorXd tmp = Eigen::RowVectorXd::Zero(2 * model.nv);
      const double lamk = lambda(k_eq);
      for (int j = 0; j < num_samples + 2; ++j) {
        if (j != k_eq) {
          const double coeff = (lambda(j) / lamk) / (cheb_points(k_eq) - cheb_points(j));
          tmp.noalias() += coeff * (X_mat.row(k_eq) - X_mat.row(j));
        }
      }
      Xd_interp.row(ii) = tmp;

      dX_coef.col(ii).setZero();
      dX_coef(k_eq, ii) = 1.0;

      double dxd_coeff = 0.0;
      for (int j = 0; j < num_samples + 2; ++j) {
        if (j != k_eq) {
          dxd_coeff += lambda(j) / (lamk * (cheb_points(k_eq) - cheb_points(j)));
        }
      }
      dXd_coef.col(ii).setZero();
      dXd_coef(k_eq, ii) = dxd_coeff;

      continue;
    }

    // General barycentric case
    Eigen::ArrayXd w  = lambda.array() / delta.array();
    Eigen::ArrayXd w2 = lambda.array() / delta.array().square();
    const double W  = w.sum();
    const double S2 = w2.sum();

    Eigen::RowVectorXd N  = (w.matrix().transpose()) * X_mat;
    X_interp.row(ii) = N / W;

    Eigen::RowVectorXd dN = -(w2.matrix().transpose()) * X_mat;
    const double dW = -S2;
    Xd_interp.row(ii) = (dN * W - N * dW) / (W * W);

    for (int k = 0; k < num_samples + 2; ++k) {
      dX_coef(k, ii) = w(k) / W;
      dXd_coef(k, ii) = (-lambda(k) / (delta(k) * delta(k)) * W + lambda(k) / delta(k) * S2) / (W * W);
    }
  }

     //=== STEP 4: Compute derivatives at interpolation points (ALM VERSION) ==
    
    for (size_t k =0; k<num_samples; k++){
      // Accumulate gradient contributions from all interpolation points
        VecX d_P_interp_dx_k = VecX::Zero(2 * model.nv);
        VecX d_P_interp_dxd_k = VecX::Zero(2 * model.nv);
        VecX total_contribution = VecX::Zero(2 * model.nv);
      // For each interpolation point
      for (size_t ii = 0; ii < n_interpolation; ++ii) {
      // Compute H at interpolation point (needed for control Jacobians)
      xp1 = X_interp.row(ii).head(model.nv);
      xdp1 = Xd_interp.row(ii).head(model.nv);
      CRBA_D(xp1, xdp1);

      // Compute ALM derivatives at interpolation point WITH multipliers
      // This returns (dP/dx, d/dt(dP/dxd)) at the interpolation point
      VecX mu_interp_ii = mu_interp.row(ii);  // Multipliers for this interp point

      //DEBUGGER
     
      
      std::pair<VecX, VecX> derivatives = 
          alm_penalty->get_dL_dx_dL_dxd(
              X_interp.row(ii), Xd_interp.row(ii),  
              mu_interp_ii,
              H);  
      
      VecX d_penalty_dx_ii = derivatives.first;
      VecX d_penalty_dxd_ii = derivatives.second;
      
      // Chain through barycentric interpolation to Chebyshev node k
      // Note: k+1 because k=0 is interior node index, but X_mat index is k+1
      double alpha_k_ii = dX_coef(k+1, ii);  // Position coefficient
      double beta_k_ii = dXd_coef(k+1, ii);  // Velocity coefficient
      
      
      // d_P_interp_dx_k  += d_penalty_dx_ii * alpha_k_ii;
      // d_P_interp_dxd_k += d_penalty_dxd_ii * beta_k_ii;
      total_contribution += d_penalty_dx_ii * alpha_k_ii + 
                              d_penalty_dxd_ii * beta_k_ii;
      // std::cout<<"XXXXXXXXXXXXXXXXXXXXXXXX- ABOUT TO ADD INTERPOLATION STUFF TO AGHF RHS XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX"<< std::endl;
      // std::cout<<"d_penalty_dx_ii:"<<d_penalty_dx_ii<<std::endl;
      // std::cout<<"d_penalty_dxd_ii:"<<d_penalty_dxd_ii<<std::endl;

      }

    
    // Compute G_inv at Chebyshev node k
    xp1 = x.row(k).head(model.nv);
    xp2 = x.row(k).tail(model.nv);
    xdp1 = xd.row(k).head(model.nv);
    xdp2 = xd.row(k).tail(model.nv);
    CRBA_D(xp1, xdp1);
    
    
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;
    pino::computeRNEADerivatives(model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;
    pino::computeABADerivatives(model, data, xp1, xp2, zero_vec, dFD_dq, dFD_dv, H_inv);
    
    HinvTHinv = H_inv.transpose() * H_inv;
    G_inv.bottomRightCorner(model.nv, model.nv) = HinvTHinv;
    
    // Apply inverse metric and ADD to existing RHS (d/dt(dP/dxd) - dP/dx structure)
    



    AGHF_RHS_x.row(k) -= (G_inv * (total_contribution)).transpose();



    }

    //=== STEP 5: Compute multiplier dynamics dmu_interp/ds ===
    
  for (size_t ii = 0; ii < n_interpolation; ++ii) {
    // Compute constraint violations at interpolation point
    // VecX mu_interp_ii = mu_interp.row(ii);
    
    // AGHF_RHS_mu_interp.row(ii) = alm_composite_penalty->compute_multiplier_rhs(
    //     X_interp.row(ii), Xd_interp.row(ii), mu_interp_ii).transpose(); //might have to transpose this?

      VecX mu_interp_ii = mu_interp.row(ii);
    
      // Compute dmu/ds at interpolation point
      VecX dmu_interp_ds_ii = alm_penalty->compute_multiplier_rhs(
          X_interp.row(ii),   // x
          Xd_interp.row(ii),  // xd
          mu_interp_ii);      // multipliers
      
      
      AGHF_RHS_mu_interp.row(ii) = dmu_interp_ds_ii.transpose();
        
  }
}

void AghfPybindWrapper::compute_AGHF_RHS_ALM_PHASE1(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const Eigen::Ref<MatX> mu,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS_x,
    Eigen::Ref<MatX> AGHF_RHS_mu)
{
  // Checks
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  if (AGHF_RHS_x.rows() != num_samples || AGHF_RHS_x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("AGHF_RHS_x has wrong dimensions!");
  }
  if (!use_ALM_constraints)
  {
    throw std::invalid_argument("ALM constraints not initialized!");
  }


  const bool has_mu = (mu.rows() > 0 && mu.cols() >0);
  
  // temporarily skip endpoint penalties (same as ALM version)

  //#pragma omp parallel for //kinda unsafe
  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);
    d_penalty_dx.setZero();           // Clear member variable
    d_dt_d_penalty_dxd.setZero();
    // compute inertia matrix related terms (H and H_dot)
    CRBA_D(xp1, xdp1);

    // compute the grouped Coriolis and gravity term C.
    // nonLinearEffects(xp1, xp2) is the same as RNEA(xp1, xp2, 0) = C
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;

    // compute derivatives of the grouped Coriolis and gravity term
    pino::computeRNEADerivatives(
        model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;

    // Compute dynamics data for DF constraint (same as Phase 2)
    

    if (alm_composite_penalty) {
      pino::computeABADerivatives(model, data, xp1, xp2, zero_vec, dFD_dq, dFD_dv, H_inv);
    FD_0 = data.ddq;
    alm_composite_penalty->set_dynamics_data_for_feasibility(dFD_dq, dFD_dv, FD_0);
    //alm_composite_penalty->set_xdd_for_feasibility(xdd.row(i));
    }
    // Simplified Omega terms (Phase 1 style)
    
    Omega_1.head(model.nv) = 2 * k * (xddp1 - scaling * xdp2);
    Omega_1.tail(model.nv) = VecX::Zero(model.nv);

    Omega_2 = VecX::Zero(2 * model.nv);

    Omega_3.head(model.nv) = VecX::Zero(model.nv);
    // here is a bug, the sign is wrong<-how old is this comment bro
    Omega_3.tail(model.nv) = 2 * k * (scaling * xdp1 - pow(scaling, 2) * xp2);

    Omega_4 = VecX::Zero(2 * model.nv);

    model.gravity.linear()(2) = -9.81;  // set the gravity back to normal

    // Compute ALM Penalties
    // if (has_mu){
    // std::pair<VecX, VecX> alm_derivatives = 
    //     alm_penalty->compute_derivatives_with_multipliers(
    //         x.row(i), xd.row(i), xdd.row(i), mu.row(i),
    //         H, H_dot, C_dot);

    // VecX d_penalty_dx = alm_derivatives.first;
    // VecX d_dt_d_penalty_dxd = alm_derivatives.second;
    //     }
    if (has_mu){
    std::pair<VecX, VecX> alm_derivatives = 
        alm_penalty->compute_derivatives_with_multipliers(
            x.row(i), xd.row(i), xdd.row(i), mu.row(i),
            H, H_dot, C_dot);
    
    d_penalty_dx = alm_derivatives.first;
    d_dt_d_penalty_dxd = alm_derivatives.second;
        }
    // std::cout << "Phase 1" << std::endl;
    // std::cout << "d_penalty_dx" << d_penalty_dx << std::endl;
    // std::cout << "d_dt_d_penalty_dxd" << d_dt_d_penalty_dxd << std::endl;
    // //
    // std::cout << "The dynamics term on the RHS:" << (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) << std::endl;
    // Assemble trajectory RHS (without G_inv - treat as identity matrix)
    // TODO: check math for G_inv = identity matrix?
    AGHF_RHS_x.row(i) = (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
                        (d_dt_d_penalty_dxd - d_penalty_dx);

    // Compute multiplier RHS
    if (has_mu){
    AGHF_RHS_mu.row(i) = alm_penalty->compute_multiplier_rhs(
        x.row(i), xd.row(i), mu.row(i));
    }
    

    // AGHF_RHS_mu.row(i) = alm_penalty->compute_multiplier_rhs(
    //     x.row(i), xd.row(i), mu.row(i));
  }
 
}

void AghfPybindWrapper::compute_AGHF_RHS(const Eigen::Ref<MatX> x,
                                         const Eigen::Ref<MatX> xd,
                                         const Eigen::Ref<MatX> xdd,
                                         const int num_samples,
                                         const Eigen::Ref<MatX> x0_x0d_x0dd,
                                         const Eigen::Ref<MatX> xf_xfd_xfdd,
                                         Eigen::Ref<MatX> AGHF_RHS)
{
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  if (AGHF_RHS.rows() != num_samples || AGHF_RHS.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("AGHF_RHS has wrong dimensions!");
  }

  // std::cout << "x:\n" << x << '\n';
  // std::cout << "xd:\n" << xd << '\n';
  // std::cout << "xdd:\n" << xdd << '\n';
  // std::cout << "x0_x0d_x0dd:\n" << x0_x0d_x0dd << '\n';
  // std::cout << "xf_xfd_xfdd:\n" << xf_xfd_xfdd << '\n';

  // compute endpoint penalties
  d_penalty0_dx.setZero();
  d_dt_d_penalty0_dxd.setZero();
  d_penaltyf_dx.setZero();
  d_dt_d_penaltyf_dxd.setZero();

  x0p1 = x0_x0d_x0dd.row(0).head(model.nv);
  x0dp1 = x0_x0d_x0dd.row(1).head(model.nv);
  CRBA_D(x0p1, x0dp1);

  // int total_b0_value = 0;
  // int total_bf_value = 0;

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    // total_b0_value +=
    // activated_penalty_at_endpoint_vec[bid]->compute_value(x0_x0d_x0dd.row(0),
    // x0_x0d_x0dd.row(1));
    std::pair<VecX, VecX> derivatives_x0 =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot);
    d_penalty0_dx += derivatives_x0.first;
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    // total_bf_value +=
    // activated_penalty_at_endpoint_vec[bid]->compute_value(xf_xfd_xfdd.row(0),
    // xf_xfd_xfdd.row(1));
    std::pair<VecX, VecX> derivatives_xf =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot);
    d_penaltyf_dx += derivatives_xf.first;
  }

  // std::cout << "b0_value: " << total_b0_value << '\n';
  // std::cout << "bf_value: " << total_bf_value << '\n';

  // std::cout << "overall db0_dxd: \n" << d_penalty0_dx << '\n';
  // std::cout << "overall dbf_dxd: \n" << d_penaltyf_dx << '\n';

  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);

    // compute inertia matrix related terms (H and H_dot)
    CRBA_D(xp1, xdp1);

    // compute the grouped Coriolis and gravity term C.
    // nonLinearEffects(xp1, xp2) is the same as RNEA(xp1, xp2, 0) = C
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;

    // compute derivatives of the grouped Coriolis and gravity term
    pino::computeRNEADerivatives(
        model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;

    // Compute the first derivatives of the forward dynamics with u=0
    pino::computeABADerivatives(
        model, data, xp1, xp2, zero_vec, dFD_dq, dFD_dv, H_inv);

    // Also get the forward dynamics with u = 0 computed during
    // computeABADerivatives
    FD_0 = data.ddq;

    VecX Fd(2 * model.nv);
    Fd << xp2, FD_0;

    // compute Omega_1
    HTH = H.transpose() * H;
    HinvTHinv = H_inv.transpose() * H_inv;
    G_inv.bottomRightCorner(model.nv, model.nv) = HinvTHinv;

    Omega_1.head(model.nv) = 2 * (xddp1 - xdp2 * scaling);
    Omega_1.tail(model.nv) =
        2 * HinvTHinv *
        (H_dot * H * xdp2 + H.transpose() * H_dot * xdp2 + HTH * xddp2 +
         (scaling) * (H_dot * C + H.transpose() * C_dot));

    Omega_2.head(model.nv) = -2 * k_inv_diag * dFD_dq.transpose() *
                             (H * C + (1 / scaling) * HTH * xdp2);
    Omega_2.tail(model.nv) = -2 * (pow(scaling, 2)) * HinvTHinv *
                             dFD_dv.transpose() *
                             (H * C + (1 / scaling) * HTH * xdp2);

    Omega_3.tail(model.nv) =
        2 * k * (pow(scaling, 4)) * HinvTHinv * ((1 / scaling) * xdp1 - xp2);

    model.gravity.setZero();  // temporarily set gravity to zero

    pino::computeRNEADerivatives(model, data, xp1, zero_vec,
                                 (1 / scaling) * xdp2 - FD_0, dID_dq, dID_dv,
                                 dID_da);

    Omega_4.head(model.nv) = k_inv_diag * (2 * dID_dq.transpose() *
                                           (H * ((1 / scaling) * xdp2 - FD_0)));

    model.gravity.linear()(2) = -9.81;  // set the gravity back to normal

    // compute penalties
    d_penalty_dx.setZero();
    d_dt_d_penalty_dxd.setZero();

    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      std::pair<VecX, VecX> derivatives =
          activated_penalty_vec[bid]->compute_derivatives(
              x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot);
      d_penalty_dx += derivatives.first;
      d_dt_d_penalty_dxd += derivatives.second;
      // std::cout << "bid: " << bid << std::endl;
      // std::cout << "d_barrier_dx: " << std::endl;
      // std::cout << d_penalty_dx << std::endl;
    }

    for (size_t pid = 0; pid < penalty_vec.size(); pid++)
    {
      // std::cout << " About to compute derivatives " << std::endl;
      std::pair<VecX, VecX> derivatives = penalty_vec[pid]->compute_derivatives(
          x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot, i);
      // std::cout<< "After compute derivatives" << std::endl;
      d_penalty_dx += derivatives.first;
      // std::cout << "after derivatives.first" << std::endl;
      d_dt_d_penalty_dxd += derivatives.second;
      // std::cout << "after derivatives.second" << std::endl;
    }

    // std::cout << "Ginv * d_barrier_dx: " << std::endl;
    // std::cout << G_inv * d_penalty_dx << std::endl;

    // std::cout << "Ginv_d_dt_dL_dxd - Ginv_dL_dx: " << std::endl;
    // std::cout << Omega_1 - (Omega_2 - Omega_3 + Omega_4) << std::endl;

    // compute AGHF_RHS
    AGHF_RHS.row(i) =
        (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
        G_inv * (d_dt_d_penalty_dxd - d_penalty_dx) +
        G_inv * (d_dt_d_penalty0_dxd -
                 (D(last, num_ps_nodes - i) * d_penalty0_dx)) +
        G_inv *
            (d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx));
  }

  // std::cout << "AGHF RHS:\n" << AGHF_RHS << '\n';
}

void AghfPybindWrapper::compute_PSAGHF_jac_PHASE1(
    const Eigen::Ref<MatX> x,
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
    penalty_deriv_and_hessian =
        activated_penalty_at_endpoint_vec[bid]->compute_hessian(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq,
            ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
    d_penalty0_dx += penalty_deriv_and_hessian.first.first;
    d_penalty_contribution0_dx += std::get<0>(penalty_deriv_and_hessian.second);
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    penalty_deriv_and_hessian =
        activated_penalty_at_endpoint_vec[bid]->compute_hessian(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq,
            ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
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
    // Compute dOmega_dx

    dOmega_dxp2.block(model.nv, 0, model.nv, model.nv) =
        -2 * pow(scaling, 2) * k_diag;

    // Compute dOmega_dxd
    dOmega_dxdp1.block(model.nv, 0, model.nv, model.nv) =
        2 * scaling * k_diag;  // from dOmega1_dxdp1

    dOmega_dxdp2.block(0, 0, model.nv, model.nv) = -2 * scaling * k_diag;

    // Compute dOmega_dxdd

    dOmega_dxddp1.block(0, 0, model.nv, model.nv) = 2 * k_diag;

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

    /* Build full jacobian matrices*/
    dOmega_dx_temp << dOmega_dxp1, dOmega_dxp2;
    dOmega_dxd_temp << dOmega_dxdp1, dOmega_dxdp2;
    dOmega_dxdd_temp << dOmega_dxddp1, dOmega_dxddp2;

    // Need last chain rule term. Do multiplication tensor with dGinv_dx
    dOmega_dx =
        dOmega_dx_temp + (d_penalty_contribution_dx) +
        pow(D(last, num_ps_nodes - i), 2) * d_penalty_contribution0_dx +
        pow(D(0, num_ps_nodes - i), 2) * d_penalty_contributionf_dx;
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
    penalty_deriv_and_hessian =
        activated_penalty_at_endpoint_vec[bid]->compute_hessian(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq,
            ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
    d_penalty0_dx += penalty_deriv_and_hessian.first.first;
    d_penalty_contribution0_dx += std::get<0>(penalty_deriv_and_hessian.second);
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    penalty_deriv_and_hessian =
        activated_penalty_at_endpoint_vec[bid]->compute_hessian(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq,
            ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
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

    /* Build full jacobian matrices*/
    dOmega_dx_temp << dOmega_dxp1, dOmega_dxp2;
    dOmega_dxd_temp << dOmega_dxdp1, dOmega_dxdp2;
    dOmega_dxdd_temp << dOmega_dxddp1, dOmega_dxddp2;

    penalty_contribution = d_dt_d_penalty_dxd - d_penalty_dx;
    penalty_contribution0 = d_dt_d_penalty0_dxd -
                            (D(last, num_ps_nodes - i) * d_penalty0_dx);
    penalty_contributionf =
        d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx);

    // Need last chain rule term. Do multiplication tensor with dGinv_dx
    dOmega_dx = dOmega_dx_temp + (G_inv * d_penalty_contribution_dx) +
                TensorVectorMult_3Dwith1D(penalty_contribution, dGinv_dx, 1) +
                (G_inv * (pow(D(last, num_ps_nodes - i), 2) *
                          d_penalty_contribution0_dx)) +
                TensorVectorMult_3Dwith1D(penalty_contribution0, dGinv_dx, 1) +
                (G_inv * (pow(D(0, num_ps_nodes - i), 2) *
                          d_penalty_contributionf_dx)) +
                TensorVectorMult_3Dwith1D(penalty_contributionf, dGinv_dx, 1);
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

// These function calculate RHS and fullsolve without timescaling factor. They
// are used to compare and debug.
void AghfPybindWrapper::compute_AGHF_RHS_no_timescaling(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS)
{
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  if (AGHF_RHS.rows() != num_samples || AGHF_RHS.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("AGHF_RHS has wrong dimensions!");
  }

  // compute endpoint penalties
  d_penalty0_dx.setZero();
  d_dt_d_penalty0_dxd.setZero();
  d_penaltyf_dx.setZero();
  d_dt_d_penaltyf_dxd.setZero();

  x0p1 = x0_x0d_x0dd.row(0).head(model.nv);
  x0dp1 = x0_x0d_x0dd.row(1).head(model.nv);
  CRBA_D(x0p1, x0dp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    std::pair<VecX, VecX> derivatives_x0 =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot);
    d_penalty0_dx += derivatives_x0.first;
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    std::pair<VecX, VecX> derivatives_xf =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot);
    d_penaltyf_dx += derivatives_xf.first;
  }

  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);

    // compute inertia matrix related terms (H and H_dot)
    CRBA_D(xp1, xdp1);

    // compute the grouped Coriolis and gravity term C.
    // nonLinearEffects(xp1, xp2) is the same as RNEA(xp1, xp2, 0) = C
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;

    // compute derivatives of the grouped Coriolis and gravity term
    pino::computeRNEADerivatives(
        model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;

    // Compute the first derivatives of the forward dynamics with u=0
    pino::computeABADerivatives(
        model, data, xp1, xp2, zero_vec, dFD_dq, dFD_dv, H_inv);

    // Also get the forward dynamics with u = 0 computed during
    // computeABADerivatives
    FD_0 = data.ddq;

    VecX Fd(2 * model.nv);
    Fd << xp2, FD_0;

    // compute Omega_1
    HTH = H.transpose() * H;
    HinvTHinv = H_inv.transpose() * H_inv;
    G_inv.bottomRightCorner(model.nv, model.nv) = HinvTHinv;

    Omega_1.head(model.nv) = 2 * (xddp1 - xdp2);
    Omega_1.tail(model.nv) =
        2 * HinvTHinv *
        (H_dot * H * xdp2 + H_dot * C + H.transpose() * H_dot * xdp2 +
         HTH * xddp2 + H.transpose() * C_dot);

    // std::cout << "Omega1 computed" << std::endl;

    // compute Omega_2
    Omega_2.head(model.nv) =
        -2 * k_inv_diag * dFD_dq.transpose() * (H * C + HTH * xdp2);
    Omega_2.tail(model.nv) =
        -2 * HinvTHinv * dFD_dv.transpose() * (H * C + HTH * xdp2);

    // std::cout << "Omega2 computed" << std::endl;
    //  compute Omega_3
    Omega_3.tail(model.nv) = 2 * k * HinvTHinv * (xdp1 - xp2);

    // std::cout << "Omega3 computed" << std::endl;

    // compute Omega_4
    model.gravity.setZero();  // temporarily set gravity to zero

    // Use computeRNEADerivatives to compute dID_dq which now stores d H*(xdp2 -
    // FD_0) dq
    pino::computeRNEADerivatives(
        model, data, xp1, zero_vec, xdp2 - FD_0, dID_dq, dID_dv, dID_da);

    Omega_4.head(model.nv) =
        k_inv_diag * (2 * dID_dq.transpose() * (H * (xdp2 - FD_0)));

    model.gravity.linear()(2) = -9.81;  // set the gravity back to normal

    // std::cout << "Omega4 computed" << std::endl;

    // compute penalties

    d_penalty_dx = VecX::Zero(2 * model.nv);
    d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);

    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      std::pair<VecX, VecX> derivatives =
          activated_penalty_vec[bid]->compute_derivatives(
              x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot);
      d_penalty_dx += derivatives.first;
      d_dt_d_penalty_dxd += derivatives.second;
      // std::cout << "bid: " << bid << std::endl;
      // std::cout << "d_barrier_dx: " << std::endl;
      // std::cout << d_penalty_dx << std::endl;
    }

    // std::cout << "Barrier computed" << std::endl;

    // std::cout << "Ginv * d_barrier_dx: " << std::endl;
    // std::cout << G_inv * d_penalty_dx << std::endl;

    // std::cout << "Ginv_d_dt_dL_dxd - Ginv_dL_dx: " << std::endl;
    // std::cout << Omega_1 - (Omega_2 - Omega_3 + Omega_4) << std::endl;

    // compute AGHF_RHS
    AGHF_RHS.row(i) =
        (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
        G_inv * (d_dt_d_penalty_dxd - d_penalty_dx) +
        G_inv * (d_dt_d_penalty0_dxd -
                 (D(last, num_ps_nodes - i) * d_penalty0_dx)) +
        G_inv *
            (d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx));
  }
}

void AghfPybindWrapper::compute_AGHF_RHS_PHASE1(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS)
{
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  if (AGHF_RHS.rows() != num_samples || AGHF_RHS.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("AGHF_RHS has wrong dimensions!");
  }

  // compute endpoint penalties
  d_penalty0_dx.setZero();
  d_dt_d_penalty0_dxd.setZero();
  d_penaltyf_dx.setZero();
  d_dt_d_penaltyf_dxd.setZero();

  x0p1 = x0_x0d_x0dd.row(0).head(model.nv);
  x0dp1 = x0_x0d_x0dd.row(1).head(model.nv);
  CRBA_D(x0p1, x0dp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    std::pair<VecX, VecX> derivatives_x0 =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot);
    d_penalty0_dx += derivatives_x0.first;
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    std::pair<VecX, VecX> derivatives_xf =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot);
    d_penaltyf_dx += derivatives_xf.first;
  }

  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);

    // compute inertia matrix related terms (H and H_dot)
    CRBA_D(xp1, xdp1);

    // compute the grouped Coriolis and gravity term C.
    // nonLinearEffects(xp1, xp2) is the same as RNEA(xp1, xp2, 0) = C
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;

    // compute derivatives of the grouped Coriolis and gravity term
    pino::computeRNEADerivatives(
        model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;

    // need further discussion, we have this extra k because we are ignoring the
    // G_inv, maybe we need to get rid of this k
    Omega_1.head(model.nv) = 2 * k * (xddp1 - scaling * xdp2);
    Omega_1.tail(model.nv) = VecX::Zero(model.nv);

    Omega_2 = VecX::Zero(2 * model.nv);

    Omega_3.head(model.nv) = VecX::Zero(model.nv);
    // here is a bug, the sign is wro
    Omega_3.tail(model.nv) = 2 * k * (scaling * xdp1 - pow(scaling, 2) * xp2);

    Omega_4 = VecX::Zero(2 * model.nv);

    model.gravity.linear()(2) = -9.81;  // set the gravity back to normal

    d_penalty_dx = VecX::Zero(2 * model.nv);
    d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);

    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      std::pair<VecX, VecX> derivatives =
          activated_penalty_vec[bid]->compute_derivatives(
              x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot);
      d_penalty_dx += derivatives.first;
      d_dt_d_penalty_dxd += derivatives.second;
      // std::cout << "bid: " << bid << std::endl;
      // std::cout << "d_barrier_dx: " << std::endl;
      // std::cout << d_penalty_dx << std::endl;
    }

    // compute AGHF_RHS
    // AGHF_RHS_no_barrier.row(i) =
    // Omega_1 - (Omega_2 - Omega_3 + Omega_4);

    // TODO: check math for G_inv = identity matrix?
    AGHF_RHS.row(i) =
        (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
        (d_dt_d_penalty_dxd - d_penalty_dx) +
        (d_dt_d_penalty0_dxd -
         (D(last, num_ps_nodes - i) * d_penalty0_dx)) +
        (d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx));
    // std::cout << "AGHF RHS:\n" << AGHF_RHS << '\n';
  }
}

void AghfPybindWrapper::compute_AGHF_RHS_PHASE1_no_timescaling(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS)
{
  if (x.rows() != num_samples || x.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.rows() != num_samples || xd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  if (xdd.rows() != num_samples || xdd.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("xdd has wrong dimensions!");
  }
  if (AGHF_RHS.rows() != num_samples || AGHF_RHS.cols() != 2 * model.nv)
  {
    throw std::invalid_argument("AGHF_RHS has wrong dimensions!");
  }

  // compute endpoint penalties
  d_penalty0_dx.setZero();
  d_dt_d_penalty0_dxd.setZero();
  d_penaltyf_dx.setZero();
  d_dt_d_penaltyf_dxd.setZero();

  x0p1 = x0_x0d_x0dd.row(0).head(model.nv);
  x0dp1 = x0_x0d_x0dd.row(1).head(model.nv);
  CRBA_D(x0p1, x0dp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    std::pair<VecX, VecX> derivatives_x0 =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot);
    d_penalty0_dx += derivatives_x0.first;
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    std::pair<VecX, VecX> derivatives_xf =
        activated_penalty_at_endpoint_vec[bid]->compute_derivatives(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot);
    d_penaltyf_dx += derivatives_xf.first;
  }

  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(model.nv);
    xp2 = x.row(i).tail(model.nv);
    xdp1 = xd.row(i).head(model.nv);
    xdp2 = xd.row(i).tail(model.nv);
    xddp1 = xdd.row(i).head(model.nv);
    xddp2 = xdd.row(i).tail(model.nv);
    // MatX AGHF_RHS_no_barrier(num_samples, 2 * model.nv);

    // compute inertia matrix related terms (H and H_dot)
    CRBA_D(xp1, xdp1);

    // compute the grouped Coriolis and gravity term C.
    // nonLinearEffects(xp1, xp2) is the same as RNEA(xp1, xp2, 0) = C
    nonLinearEffects(model, data, xp1, xp2);
    C = data.nle;

    // compute derivatives of the grouped Coriolis and gravity term
    pino::computeRNEADerivatives(
        model, data, xp1, xp2, zero_vec, dC_dq, dC_dv, dC_da);
    C_dot = dC_dq * xdp1 + dC_dv * xdp2;

    // need further discussion, we have this extra k because we are ignoring the
    // G_inv, maybe we need to get rid of this k
    Omega_1.head(model.nv) = 2 * k * (xddp1 - xdp2);
    Omega_1.tail(model.nv) = VecX::Zero(model.nv);

    Omega_2 = VecX::Zero(2 * model.nv);

    Omega_3.head(model.nv) = VecX::Zero(model.nv);
    Omega_3.tail(model.nv) = 2 * k * (xdp1 - xp2);

    Omega_4 = VecX::Zero(2 * model.nv);

    // compute penalties
    d_penalty_dx = VecX::Zero(2 * model.nv);
    d_dt_d_penalty_dxd = VecX::Zero(2 * model.nv);

    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      std::pair<VecX, VecX> derivatives =
          activated_penalty_vec[bid]->compute_derivatives(
              x.row(i), xd.row(i), xdd.row(i), H, H_dot, C_dot);
      d_penalty_dx += derivatives.first;
      d_dt_d_penalty_dxd += derivatives.second;
      // std::cout << "bid: " << bid << std::endl;
      // std::cout << "d_barrier_dx: " << std::endl;
      // std::cout << d_penalty_dx << std::endl;
    }

    // compute AGHF_RHS
    // AGHF_RHS_no_barrier.row(i) =
    // Omega_1 - (Omega_2 - Omega_3 + Omega_4);
    AGHF_RHS.row(i) =
        (Omega_1 - (Omega_2 - Omega_3 + Omega_4)) +
        (d_dt_d_penalty_dxd - d_penalty_dx) +
        (d_dt_d_penalty0_dxd -
         (D(last, num_ps_nodes - i) * d_penalty0_dx)) +
        (d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx));

    // std::cout << "for node " << i << ":\n, the computed penalty = " <<
    // penalty << "." << std::endl; std::cout << "AGHF_RHS_no_barrier:\n" <<
    // AGHF_RHS_no_barrier.row(i) << std::endl; std::cout << "AGHF_RHS:\n" <<
    // AGHF_RHS.row(i) << std::endl;
  }
}

void AghfPybindWrapper::compute_PSAGHF_jac_no_timescaling(
    const Eigen::Ref<MatX> x,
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
    penalty_deriv_and_hessian =
        activated_penalty_at_endpoint_vec[bid]->compute_hessian(
            x0_x0d_x0dd.row(0), x0_x0d_x0dd.row(1), x0_x0d_x0dd.row(2), H,
            H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq,
            ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
    d_penalty0_dx += penalty_deriv_and_hessian.first.first;
    d_penalty_contribution0_dx += std::get<0>(penalty_deriv_and_hessian.second);
  }

  xfp1 = xf_xfd_xfdd.row(0).head(model.nv);
  xfdp1 = xf_xfd_xfdd.row(1).head(model.nv);
  CRBA_D(xfp1, xfdp1);

  for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
  {
    penalty_deriv_and_hessian =
        activated_penalty_at_endpoint_vec[bid]->compute_hessian(
            xf_xfd_xfdd.row(0), xf_xfd_xfdd.row(1), xf_xfd_xfdd.row(2), H,
            H_dot, C_dot, dHdot_dq, dH_dq, dCdot_dxp1, dCdot_dxp2, ddID_ddq,
            ddID_ddv, ddID_dqdv, ddID_dadq, dC_dq, dC_dv);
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
    xdp2_p_FD = xdp2 - FD_0;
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
    gamma = H_dot * (H * xdp2 + C) + H * (H_dot * xdp2 + H * xddp2 + C_dot);

    // Compute dCdot_dxp1 and dCdot_dxp2
    get_Cdot_D(xdp1, xdp2, ddC_ddq, ddC_ddv, ddC_dqdv, ddC_dvdq, dCdot_dxp1,
               dCdot_dxp2);

    // compute dgamma_dxp1
    H_xdp2_p_C = H * xdp2 + C;
    Hdot_xdp2_p_H_xddp2_p_Cdot = H_dot * xdp2 + H * xddp2 + C_dot;

    dH_dxp1_m_xdp2 = TensorVectorMult_3Dwith1D(xdp2, dH_dq, 1);
    dgamma_dxp1 =
        TensorVectorMult_3Dwith1D(H_xdp2_p_C, dHdot_dq, 1) +
        H_dot * (dH_dxp1_m_xdp2 + dC_dq) +
        TensorVectorMult_3Dwith1D(Hdot_xdp2_p_H_xddp2_p_Cdot, dH_dq, 1) +
        H * (TensorVectorMult_3Dwith1D(xdp2, dHdot_dq, 1) +
             TensorVectorMult_3Dwith1D(xddp2, dH_dq, 1) + dCdot_dxp1);

    // Compute the partials of Omega_1
    dOmega1_dxp1.block(model.nv, 0, model.nv, model.nv) =
        2 * (TensorVectorMult_3Dwith1D(gamma, HinvTHinv_dxp1, 1) +
             HinvTHinv * dgamma_dxp1);

    dOmega1_dxp2.block(model.nv, 0, model.nv, model.nv) =
        2 * HinvTHinv *
        (H_dot * dC_dv + H * dCdot_dxp2);  // 2 * HinvTHinv * dgamma_dxp2

    twoC_p_2H_xdp2 = 2 * (C + H * xdp2);
    H_2C_p_2H_xdp2 = H * twoC_p_2H_xdp2;

    // Compute alpha terms
    neg_dFD_dq_T = -dFD_dq.transpose();
    neg_dFD_dv_T = -dFD_dv.transpose();

    alpha1 = neg_dFD_dq_T * H_2C_p_2H_xdp2;
    alpha2 = neg_dFD_dv_T * H_2C_p_2H_xdp2;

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
                     2 * H * (dC_dq + dH_dxp1_m_xdp2);

    two_H_dC_dxp2 = 2 * H * dC_dv;

    d_alpha1_dxp1 =
        TensorVectorMult_3Dwith1D(H_2C_p_2H_xdp2, neg_ddFD_ddq_T, 1) +
        neg_dFD_dq_T * dalpha_b_block;

    d_alpha1_dxp2 =
        TensorVectorMult_3Dwith1D(H_2C_p_2H_xdp2, neg_ddFD_dqdv_T, 1) +
        neg_dFD_dq_T * two_H_dC_dxp2;

    // Compute derivatives of alpha2
    d_alpha2_dxp1 =
        TensorVectorMult_3Dwith1D(H_2C_p_2H_xdp2, neg_ddFD_dvdq_T, 1) +
        neg_dFD_dv_T * dalpha_b_block;

    d_alpha2_dxp2 =
        TensorVectorMult_3Dwith1D(H_2C_p_2H_xdp2, neg_ddFD_ddv_T, 1) +
        neg_dFD_dv_T * two_H_dC_dxp2;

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

    xdp1_m_xp2 = xdp1 - xp2;

    // Compute the partials of (Omega_2 - Omega_3 + Omega_4) wrt xp1 as
    // dOmega234_dxp1
    dOmega234_dxp1.block(0, 0, model.nv, model.nv) =
        k_inv_diag * d_alpha1_dxp1 +   // from dOmega2_dxp1
        2 * k_inv_diag * dGAMMA_dxp1;  // from dOmega4_dxp1

    dOmega234_dxp1.block(model.nv, 0, model.nv, model.nv) =
        TensorVectorMult_3Dwith1D(
            alpha2, HinvTHinv_dxp1, 1) +  // from dOmega2_dxp1
        HinvTHinv * d_alpha2_dxp1 +       // from dOmega2_dxp1
        -2 * k *
            TensorVectorMult_3Dwith1D(xdp1_m_xp2, HinvTHinv_dxp1,
                                      1);  // from dOmega3_dxp1

    // Compute the partials of (Omega_2 - Omega_3 + Omega_4) wrt xp2 as
    // dOmega234_dxp2
    dOmega234_dxp2.block(0, 0, model.nv, model.nv) =
        k_inv_diag * (d_alpha1_dxp2 +    // from dOmega2_dxp2
                      2 * dGAMMA_dxp2);  // from dOmega4_dxp2

    dOmega234_dxp2.block(model.nv, 0, model.nv, model.nv) =
        HinvTHinv * (d_alpha2_dxp2   // from dOmega2_dxp2
                     + 2 * k_diag);  // from dOmega3_dxp2

    dOmega_dxp1 = dOmega1_dxp1 - dOmega234_dxp1;
    dOmega_dxp2 = dOmega1_dxp2 - dOmega234_dxp2;

    // Compute dgamma_dxdp1
    dgamma_dxdp1 =
        TensorVectorMult_3Dwith1D(H_xdp2_p_C, dH_dq, 1) +  // dH_dq_H_xdp2_p_C
        H * (dH_dxp1_m_xdp2 + dC_dq);

    // Compute dgamma_dxdp2
    dgamma_dxdp2 = H_dot * H + H * (H_dot + dC_dv);

    // Compute dOmega_dxdp1
    dOmega_dxdp1.block(model.nv, 0, model.nv, model.nv) =
        2 * HinvTHinv * (dgamma_dxdp1 + k_diag);  // from dOmega1_dxdp1

    // Compute dGAMMA_dxdp2
    dH_dxp1_I_temp = TensorMatrixMult_3Dwith2D(eye_modelnv, dH_dq, 1, 0);
    dH_dxp1_I = dH_dxp1_I_temp.shuffle(GAMMA_shuffle_dims);

    dGAMMA_dxdp2 = TensorVectorMult_3Dwith1D(H_xdp2_p_FD, dH_dxp1_I, 1) +
                   dH_dxp1_xp2_p_FD.transpose() * H;

    dOmega_dxdp2.block(0, 0, model.nv, model.nv) =
        -2 * eye_modelnv +  // from dOmega1_dxdp1
        -2 * k_inv_diag *
            (neg_dFD_dq_T * HTH +  // from dOmega2_dxdp2 (dalpha1_dxdp2 term)
             dGAMMA_dxdp2);        // from dOmega4_dxdp2

    dOmega_dxdp2.block(model.nv, 0, model.nv, model.nv) =
        2 * HinvTHinv *
        (dgamma_dxdp2 +         // from dOmega1_dxdp2
         -neg_dFD_dv_T * HTH);  // from dOmega2_dxdp2 (dalpha2_dxdp2 term)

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

    /* Build full jacobian matrices*/
    dOmega_dx_temp << dOmega_dxp1, dOmega_dxp2;
    dOmega_dxd_temp << dOmega_dxdp1, dOmega_dxdp2;
    dOmega_dxdd_temp << dOmega_dxddp1, dOmega_dxddp2;

    penalty_contribution = d_dt_d_penalty_dxd - d_penalty_dx;
    penalty_contribution0 = d_dt_d_penalty0_dxd -
                            (D(last, num_ps_nodes - i) * d_penalty0_dx);
    penalty_contributionf =
        d_dt_d_penaltyf_dxd - (D(0, num_ps_nodes - i) * d_penaltyf_dx);

    // Need last chain rule term. Do multiplication tensor with dGinv_dx
    dOmega_dx = dOmega_dx_temp + (G_inv * d_penalty_contribution_dx) +
                TensorVectorMult_3Dwith1D(penalty_contribution, dGinv_dx, 1) +
                (G_inv * (pow(D(last, num_ps_nodes - i), 2) *
                          d_penalty_contribution0_dx)) +
                TensorVectorMult_3Dwith1D(penalty_contribution0, dGinv_dx, 1) +
                (G_inv * (pow(D(0, num_ps_nodes - i), 2) *
                          d_penalty_contributionf_dx)) +
                TensorVectorMult_3Dwith1D(penalty_contributionf, dGinv_dx, 1);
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

void AghfPybindWrapper::compute_AGHF_RHS_doubleint(const Eigen::Ref<MatX> x,
                                                   const Eigen::Ref<MatX> xd,
                                                   const Eigen::Ref<MatX> xdd,
                                                   const int num_samples,
                                                   Eigen::Ref<MatX> AGHF_RHS)
{
  int N = x.cols() / 2;

  // Allocate joint configuration as well as joint velocity and torque
  xp1 = VecX::Zero(N);
  xp2 = VecX::Zero(N);
  xdp1 = VecX::Zero(N);
  xdp2 = VecX::Zero(N);
  xddp1 = VecX::Zero(N);
  xddp2 = VecX::Zero(N);

  VecX AGHF_RHS_i = VecX::Zero(2 * N);
  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(N);
    xp2 = x.row(i).tail(N);
    xdp1 = xd.row(i).head(N);
    xdp2 = xd.row(i).tail(N);
    xddp1 = xdd.row(i).head(N);
    xddp2 = xdd.row(i).tail(N);

    // compute AGHF_RHS
    AGHF_RHS_i << xdp2 * (-2.0) + xddp1 * 2.0,
        xddp2 * 2.0 - k * (xp2 - xdp1) * 2.0;
    AGHF_RHS.row(i) = AGHF_RHS_i;
  }
}

void AghfPybindWrapper::compute_AGHF_RHS_doubleint_vel_cons(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const int num_samples,
    Eigen::Ref<MatX> AGHF_RHS)
{
  int N = x.cols() / 2;
  // Allocate joint configuration as well as joint velocity and torque
  xp1 = VecX::Zero(N);
  xp2 = VecX::Zero(N);
  xdp1 = VecX::Zero(N);
  xdp2 = VecX::Zero(N);
  xddp1 = VecX::Zero(N);
  xddp2 = VecX::Zero(N);

  VecX AGHF_RHS_i = VecX::Zero(2 * N);
  for (size_t i = 0; i < num_samples; i++)
  {
    // get x information at each sample
    xp1 = x.row(i).head(N);
    xp2 = x.row(i).tail(N);
    xdp1 = xd.row(i).head(N);
    xdp2 = xd.row(i).tail(N);
    xddp1 = xdd.row(i).head(N);
    xddp2 = xdd.row(i).tail(N);

    // Calculate t2, t3, t4, and t5
    Eigen::VectorXd t2 = xp2.array() * 2.0;
    Eigen::VectorXd t3 = xp2.array() * 5.0e+1;
    Eigen::VectorXd t4 = t3.array() + 2.5e+2;
    Eigen::VectorXd t5 = t3.array() - 2.5e+2;

    // Calculate t6 and t7 using the hyperbolic tangent function (tanh)
    Eigen::VectorXd t6 = Eigen::tanh(t4.array());
    Eigen::VectorXd t7 = Eigen::tanh(t5.array());

    VecX a =
        xddp2.array() * 2.0 - k * (xp2 - xdp1).array() * 2.0 -
        k * (t6.array().pow(2) * 2.5e+1 - 2.5e+1) * (xp2.array() + 5.0).pow(2) +
        k * (t7.array().pow(2) * 2.5e+1 - 2.5e+1) * (xp2.array() - 5.0).pow(2) +
        k * (t6.array() / 2.0 - 1.0 / 2.0) * (t2.array() + 1.0e+1) -
        k * (t7.array() / 2.0 + 1.0 / 2.0) * (t2.array() - 1.0e+1);

    // compute AGHF_RHS
    AGHF_RHS_i << xdp2 * (-2.0) + xddp1 * 2.0, a;

    AGHF_RHS.row(i) = AGHF_RHS_i;
  }
}

void AghfPybindWrapper::compute_AGHF_RHS_spiral(const Eigen::Ref<MatX> x,
                                                const Eigen::Ref<MatX> xd,
                                                const Eigen::Ref<MatX> xdd,
                                                const int num_samples,
                                                Eigen::Ref<MatX> AGHF_RHS)
{
  int N = x.cols() / 2;
  // Allocate joint configuration as well as joint velocity and torque
  xp1 = VecX::Zero(N);
  xp2 = VecX::Zero(N);
  xdp1 = VecX::Zero(N);
  xdp2 = VecX::Zero(N);
  xddp1 = VecX::Zero(N);
  xddp2 = VecX::Zero(N);

  for (size_t i = 0; i < num_samples; i++)
  {
    xp1 = x.row(i).head(N);
    xp2 = x.row(i).tail(N);
    xdp1 = xd.row(i).head(N);
    xdp2 = xd.row(i).tail(N);
    xddp1 = xdd.row(i).head(N);
    xddp2 = xdd.row(i).tail(N);

    VecX t2 = xdp1 * 4.0;
    VecX t3 = xdp2 * 4.0;
    VecX t4 = x.row(i).head(N) * (1.4e+1 / 5.0);
    VecX t5 = x.row(i).tail(N) * (1.4e+1 / 5.0);
    VecX t6 = t3 - t5 - x.row(i).head(N) * (4.9e+1 / 5.0e+1) + xddp1 * 2.0 +
              (t3 + t5 - x.row(i).head(N) * 8.0) / k;
    VecX t7 = -t2 + t4 - x.row(i).tail(N) * (4.9e+1 / 5.0e+1) + xddp2 * 2.0 -
              k * (t2 + t4 + x.row(i).tail(N) * 8.0);

    // Concatenate t6 and t7 into a single row of AGHF_RHS
    AGHF_RHS.row(i) << t6.transpose(), t7.transpose();
  }
}


std::tuple<std::vector<AghfPybindWrapper::MatX>,
           std::vector<AghfPybindWrapper::MatX>,
           std::vector<AghfPybindWrapper::MatX>>
AghfPybindWrapper::get_constraint_violations() {
    return std::make_tuple(g_value_for_upper_and_lower,
                           g_value_for_input_upper_and_lower,
                           g_value_for_box_obs);
}



bool AghfPybindWrapper::constraints_checker(const Eigen::Ref<MatX> &x,
                                            const Eigen::Ref<MatX> &xd)
{
  // std::cout << "Entering constraints_checker" << std::endl;
  // std::cout << "x dimensions: " << x.rows() << " x " << x.cols() << std::endl;
  // std::cout << "xd dimensions: " << xd.rows() << " x " << xd.cols() << std::endl;
  
  // std::cout << "sphere_ineq_cons_vec size: " << sphere_ineq_cons_vec.size() << std::endl;
  // std::cout << "box_ineq_cons_vec size: " << box_ineq_cons_vec.size() << std::endl;
  g_value_for_sphere_obs.clear();
  g_value_for_upper_and_lower.clear();
  g_value_for_input_upper_and_lower.clear();
  g_value_for_input_endpoint_upper_and_lower.clear();
  g_value_for_box_obs.clear();
  
  bool flag = true;
  double curr_g = 0;
  for (size_t i = 0; i < x.rows(); i++)
  {  // x.rows() == num_samples
    const VecX &x_i = x.row(i);
    const VecX &xd_i = xd.row(i);
    // first we deal with sphere inequality constraint
    if (!sphere_ineq_cons_vec.empty())
    {
      std::cout << "Testing spherical constraints section..." << std::endl;
      // MatX joint_obs(
      //     model.joints.size(),
      //     sphere_ineq_cons_vec.size());  // initialize the matrix for ith node，
      //                                    // jth row correspond to jth joint, kth
      //                                    // column correpsond to kth obstacle
      MatX joint_obs = MatX::Zero(model.joints.size(), sphere_ineq_cons_vec.size());


      const VecX &q = x_i.head(model.nv);
      pino::forwardKinematics(model, data, q);
      pino::computeJointJacobians(model, data, q);
      pino::updateFramePlacements(model, data);

      for (int j = 1; j < model.joints.size();
           j++)  // should this start from 0 or 1?
      {
        
        auto joint_id = j;
        const VecX frame_position = data.oMi[joint_id].translation();

        for (int k = 0; k < sphere_ineq_cons_vec.size();
             k++)  // num_obstacles == sphere_ineq_cons_vec.size()
        {
          curr_g = sphere_ineq_cons_vec[k]->compute_value(frame_position);

          // if (k == 2) {
          //   std::cout << "frame[" << j << "]'s location is:\n " <<
          //   frame_position << std::endl; std::cout << "radius: " <<
          //   sphere_ineq_cons_vec[k]->obsRadius << std::endl; std::cout <<
          //   "center: " << sphere_ineq_cons_vec[k]->obsCenter << std::endl;
          //   std::cout << "\n at obs[" << k << "], curr_g = " << curr_g <<
          //   std::endl;
          // }

          joint_obs(j, k) = curr_g;  // store curr_g into the matrix

          if (curr_g > 0)
          {
            flag = false;
            std::cout << "Obstacle Violated: at node[" << i << "], frame[" << j
                      << "] violate obstacle[" << k << "]." << std::endl;
          }
        }
      }
      // push the matrix into the vector that store g value for sphere obs
      g_value_for_sphere_obs.push_back(joint_obs);
    }

    // deal with box inequality constraints
    if (!box_ineq_cons_vec.empty())
    {
    std::cout << "Testing box constraints section..." << std::endl;
    MatX joint_obs = MatX::Zero(model.joints.size(), box_ineq_cons_vec.size());
      // MatX joint_obs(
      //     model.joints.size(),
      //     box_ineq_cons_vec.size());  // initialize the matrix for ith node，
      //                                 // jth row correspond to jth joint, kth
      //                                 // column correpsond to kth obstacle
      const VecX &q = x_i.head(model.nv);
      pino::forwardKinematics(model, data, q);
      pino::computeJointJacobians(model, data, q);
      pino::updateFramePlacements(model, data);

      for (int j = 1; j < model.joints.size();
           j++)  // should this start from 0 or 1?
      {
        
        
        auto joint_id = j;
        const VecX frame_position = data.oMi[joint_id].translation();
        
        pino::Data::Matrix6x J(6, model.nv);  // move elsewhere soon
        MatX dFK_dx = MatX::Zero(3, 2 * model.nv);
        Eigen::VectorXd db_dx_obs = Eigen::VectorXd::Zero(2 * model.nv);
        // Compute FK Jacobian
        J.setZero();
        pino::getJointJacobian(
            model, data, joint_id, pino::LOCAL_WORLD_ALIGNED, J);
        // std::cout << "J value before loop: " << J << std::endl;
        // std::cout <<"q value before loop: " << q.transpose() << std::endl;

        // frame_position_jacobian = J.topRows(3);
        dFK_dx.leftCols(model.nv) = J.topRows(3);

        for (int k = 0; k < box_ineq_cons_vec.size();
             k++)  // num_obstacles == sphere_ineq_cons_vec.size()
        {
          
          
          curr_g = box_ineq_cons_vec[k]->compute_value(
              frame_position, joint_sphere_radius_vec[j - 1]);
          
          
          // Compute dg/dx of the box inequality constraint
          db_dx_obs =
              box_ineq_cons_vec[k]->compute_derivative(frame_position, dFK_dx);

          // std::cout << "Box Obstacle gvalue = "<< curr_g << " : at node[" <<
          // i << "], frame[" << j
          //           << "] violate obstacle[" << k << "]." << std::endl;
          joint_obs(j, k) = curr_g;  // store curr_g into the matrix

          if (curr_g > 0)
          {
            flag = false;
            std::cout << "Obstacle Violated: at node[" << i << "], frame[" << j
                      << "] violate obstacle[" << k << "]. curr_g: " << curr_g
                      << std::endl;
            // std::cout << "db_dx_obs: " << db_dx_obs.transpose() << std::endl;
            // std::cout << "dFK_dx value: " << dFK_dx << std::endl;
            // std::cout << "frame_position: " << frame_position.transpose()
            //           << std::endl;
            // std::cout << "J value: " << J << std::endl;
            // std::cout << "q value: " << q.transpose() << std::endl;
          }
        }
      }
      // push the matrix into the vector that store g value for sphere obs
      g_value_for_box_obs.push_back(joint_obs);
    }

    // then we deal with lower_diff and upper_diff
    // first we need to make sure that the vectors are non empty
    
    if (!upper_diff_ineq_cons_vec.empty())
    {
      
      if (upper_diff_ineq_cons_vec.size() != lower_diff_ineq_cons_vec.size() ||
          upper_diff_ineq_cons_vec.size() != x_i.size())
      {
        throw std::invalid_argument(
            "upper_diff_ineq_cons_vec and lower_diff_ineq_cons_vec have "
            "different size!");
      }

      //MatX state_upperlower(x_i.size(), 2);
      MatX state_upperlower = MatX::Zero(x_i.size(), 2);

      for (size_t j = 0; j < upper_diff_ineq_cons_vec.size(); j++)
      {  // x_i size == upper_diff_ineq_cons_vec
        // for each element x_ij in matrix x, iterate through first row then
        // column, check whether x_ij violate any constraints
        double x_ij = x_i(j);
        // first deal with upper
        curr_g = upper_diff_ineq_cons_vec[j]->compute_value(x_ij);
        state_upperlower(j, 0) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Upper State Limit Violated: at node[" << i
                    << "], state limit[" << j
                    << "] violated. Actual x = " << x_ij << ", x_upper_limit = "
                    << upper_diff_ineq_cons_vec[j]->upper_limit << std::endl;
        }

        curr_g = lower_diff_ineq_cons_vec[j]->compute_value(x_ij);
        state_upperlower(j, 1) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Lower State Limit Violated: at node[" << i
                    << "], state limit[" << j
                    << "] violated. Actual x = " << x_ij << ", x_lower_limit = "
                    << lower_diff_ineq_cons_vec[j]->lower_limit << std::endl;
        }
      }
      g_value_for_upper_and_lower.push_back(state_upperlower);
    }

    // lastly we deal with input constraints
    //std::cout << "Entering endpoint limits..." << std::endl;
    if ((i == 0 || i == x.rows() - 1) &&
        !upper_diff_input_endpoint_ineq_cons_vec.empty())
    {
      if (upper_diff_input_endpoint_ineq_cons_vec.size() !=
          lower_diff_input_endpoint_ineq_cons_vec.size())
      {
        throw std::invalid_argument(
            "upper_diff_input_endpoint_ineq_cons_vec and "
            "lower_diff_input_endpoint_ineq_cons_vec have different sizes!");
      }

      MatX input_endpoint_upperlower(
          upper_diff_input_endpoint_ineq_cons_vec.size(), 2);

      VecX q = x_i.head(model.nv);
      VecX v = x_i.tail(model.nv);
      VecX a = xd_i.tail(model.nv);
      VecX u = pino::rnea(model, data, q, v, a);

      for (size_t j = 0; j < upper_diff_input_endpoint_ineq_cons_vec.size();
           j++)
      {
        double u_j = u(j);
        curr_g = upper_diff_input_endpoint_ineq_cons_vec[j]->compute_value(u_j);
        input_endpoint_upperlower(j, 0) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Upper endpoint input limit violated: at node [" << i
                    << "], input limit[" << j
                    << "] violated. Actual u = " << u_j << ", u_upper_limit = "
                    << upper_diff_input_endpoint_ineq_cons_vec[j]->upper_limit
                    << std::endl;
        }
        curr_g = lower_diff_input_endpoint_ineq_cons_vec[j]->compute_value(u_j);
        input_endpoint_upperlower(j, 1) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Lower endpoint input limit violated: at node [" << i
                    << "], input limit[" << j
                    << "] violated. Actual u = " << u_j << ", u_lower_limit = "
                    << lower_diff_input_endpoint_ineq_cons_vec[j]->lower_limit
                    << std::endl;
        }
      }
      g_value_for_input_endpoint_upper_and_lower.push_back(
          input_endpoint_upperlower);
    }

    if ((i > 0 && i < x.rows() - 1) && !upper_diff_input_ineq_cons_vec.empty())
    {
      if (upper_diff_input_ineq_cons_vec.size() !=
          lower_diff_input_ineq_cons_vec.size())
      {
        throw std::invalid_argument(
            "upper_diff_input_ineq_cons_vec and lower_diff_input_ineq_cons_vec "
            "have different sizes!");
      }

      MatX input_upperlower(upper_diff_input_ineq_cons_vec.size(), 2);

      VecX q = x_i.head(model.nv);
      VecX v = x_i.tail(model.nv);
      VecX a = xd_i.tail(model.nv);
      VecX u = pino::rnea(model, data, q, v, a);

      for (size_t j = 0; j < upper_diff_input_ineq_cons_vec.size(); j++)
      {
        double u_j = u(j);
        curr_g = upper_diff_input_ineq_cons_vec[j]->compute_value(u_j);
        input_upperlower(j, 0) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Upper input limit violated: at node [" << i
                    << "], input limit[" << j
                    << "] violated. Actual u = " << u_j << ", u_upper_limit = "
                    << upper_diff_input_ineq_cons_vec[j]->upper_limit
                    << std::endl;
        }
        curr_g = lower_diff_input_ineq_cons_vec[j]->compute_value(u_j);
        input_upperlower(j, 1) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Lower input limit violated: at node [" << i
                    << "], input limit[" << j
                    << "] violated. Actual u = " << u_j << ", u_lower_limit = "
                    << lower_diff_input_ineq_cons_vec[j]->lower_limit
                    << std::endl;
        }
      }
      g_value_for_input_upper_and_lower.push_back(input_upperlower);
    }
  }
  return flag;
}

bool AghfPybindWrapper::constraints_checker_beta(const Eigen::Ref<MatX> &q,
                                                 const Eigen::Ref<MatX> &qd,
                                                 const Eigen::Ref<MatX> &u,
                                                 const Eigen::Ref<MatX> &qdd)
{
  g_value_for_sphere_obs.clear();
  g_value_for_upper_and_lower.clear();
  g_value_for_input_upper_and_lower.clear();
  g_value_for_box_obs.clear();

  bool flag = true;
  double curr_g = 0;

  MatX x = MatX(q.rows(), q.cols() + qd.cols());
  x << q, qd;

  for (size_t i = 0; i < x.rows(); i++)
  {  // x.rows() == num_samples
    const VecX &x_i = x.row(i);
    // first we deal with sphere inequality constraint
    if (!sphere_ineq_cons_vec.empty())
    {
      MatX joint_obs(
          model.joints.size(),
          sphere_ineq_cons_vec.size());  // initialize the matrix for ith node，
                                         // jth row correspond to jth joint, kth
                                         // column correpsond to kth obstacle

      const VecX &q = x_i.head(model.nv);
      pino::forwardKinematics(model, data, q);
      pino::updateFramePlacements(model, data);

      for (int j = 1; j < model.joints.size();
           j++)  // should this start from 0 or 1?
      {
        auto joint_id = j;
        const VecX frame_position = data.oMi[joint_id].translation();

        for (int k = 0; k < sphere_ineq_cons_vec.size();
             k++)  // num_obstacles == sphere_ineq_cons_vec.size()
        {
          curr_g = sphere_ineq_cons_vec[k]->compute_value(frame_position);

          // if (k == 2) {
          //   std::cout << "frame[" << j << "]'s location is:\n " <<
          //   frame_position << std::endl; std::cout << "radius: " <<
          //   sphere_ineq_cons_vec[k]->obsRadius << std::endl; std::cout <<
          //   "center: " << sphere_ineq_cons_vec[k]->obsCenter << std::endl;
          //   std::cout << "\n at obs[" << k << "], curr_g = " << curr_g <<
          //   std::endl;
          // }

          joint_obs(j, k) = curr_g;  // store curr_g into the matrix

          if (curr_g > 0)
          {
            flag = false;
            std::cout << "Obstacle Violated: at node[" << i << "], frame[" << j
                      << "] violate obstacle[" << k << "]. curr_g: " << curr_g
                      << std::endl;
          }
        }
      }
      // push the matrix into the vector that store g value for sphere obs
      g_value_for_sphere_obs.push_back(joint_obs);
    }

    // deal with box inequality constraints
    if (!box_ineq_cons_vec.empty())
    {
      MatX joint_obs(
          model.joints.size(),
          box_ineq_cons_vec.size());  // initialize the matrix for ith node，
                                      // jth row correspond to jth joint, kth
                                      // column correpsond to kth obstacle
      const VecX &q = x_i.head(model.nv);
      pino::forwardKinematics(model, data, q);
      pino::updateFramePlacements(model, data);
      for (int j = 1; j < model.joints.size();
           j++)  // should this start from 0 or 1?
      {
        auto joint_id = j;
        const VecX frame_position = data.oMi[joint_id].translation();

        for (int k = 0; k < box_ineq_cons_vec.size();
             k++)  // num_obstacles == sphere_ineq_cons_vec.size()
        {
          curr_g = box_ineq_cons_vec[k]->compute_value(
              frame_position, joint_sphere_radius_vec[j - 1]);

          joint_obs(j, k) = curr_g;  // store curr_g into the matrix

          if (curr_g > 0)
          {
            flag = false;
            std::cout << "Obstacle Violated: at node[" << i << "], frame[" << j
                      << "] violate obstacle[" << k << "]. curr_g: " << curr_g
                      << std::endl;
          }
        }
      }
      // push the matrix into the vector that store g value for sphere obs
      g_value_for_box_obs.push_back(joint_obs);
    }

    // then we deal with lower_diff and upper_diff
    // first we need to make sure that the vectors are non empty

    if (!upper_diff_ineq_cons_vec.empty())
    {
      if (upper_diff_ineq_cons_vec.size() != lower_diff_ineq_cons_vec.size() ||
          upper_diff_ineq_cons_vec.size() != x_i.size())
      {
        throw std::invalid_argument(
            "upper_diff_ineq_cons_vec and lower_diff_ineq_cons_vec have "
            "different size!");
      }

      MatX state_upperlower(x_i.size(), 2);

      for (size_t j = 0; j < upper_diff_ineq_cons_vec.size(); j++)
      {  // x_i size == upper_diff_ineq_cons_vec
        // for each element x_ij in matrix x, iterate through first row then
        // column, check whether x_ij violate any constraints
        double x_ij = x_i(j);
        // first deal with upper
        curr_g = upper_diff_ineq_cons_vec[j]->compute_value(x_ij);
        state_upperlower(j, 0) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Upper State Limit Violated: at node[" << i
                    << "], state limit[" << j
                    << "] violated. Actual x = " << x_ij << ", x_upper_limit = "
                    << upper_diff_ineq_cons_vec[j]->upper_limit << std::endl;
        }

        curr_g = lower_diff_ineq_cons_vec[j]->compute_value(x_ij);
        state_upperlower(j, 1) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Lower State Limit Violated: at node[" << i
                    << "], state limit[" << j
                    << "] violated. Actual x = " << x_ij << ", x_lower_limit = "
                    << lower_diff_ineq_cons_vec[j]->lower_limit << std::endl;
        }
      }
      g_value_for_upper_and_lower.push_back(state_upperlower);
    }

    // lastly we deal with input constraints
    if (!upper_diff_input_ineq_cons_vec.empty())
    {
      if (upper_diff_input_ineq_cons_vec.size() !=
          lower_diff_input_ineq_cons_vec.size())
      {
        throw std::invalid_argument(
            "upper_diff_input_ineq_cons_vec and lower_diff_input_ineq_cons_vec "
            "have different size!");
      }

      MatX input_upperlower(upper_diff_input_ineq_cons_vec.size(), 2);

      VecX u_i = u.row(i);

      for (size_t j = 0; j < upper_diff_input_ineq_cons_vec.size(); j++)
      {
        double u_ij = u_i(j);
        curr_g = upper_diff_input_ineq_cons_vec[j]->compute_value(u_ij);
        input_upperlower(j, 0) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Upper input limit violated: at node [" << i
                    << "], input limit[" << j
                    << "] violated. Actual u = " << u_ij << ", u_upper_limit = "
                    << upper_diff_input_ineq_cons_vec[j]->upper_limit
                    << std::endl;
        }
        curr_g = lower_diff_input_ineq_cons_vec[j]->compute_value(u_ij);
        input_upperlower(j, 1) = curr_g;
        if (curr_g > 0)
        {
          flag = false;
          std::cout << "Lower input limit violated: at node [" << i
                    << "], input limit[" << j
                    << "] violated. Actual u = " << u_ij << ", u_lower_limit = "
                    << lower_diff_input_ineq_cons_vec[j]->lower_limit
                    << std::endl;
        }
      }
      g_value_for_input_upper_and_lower.push_back(input_upperlower);
    }
  }
  return flag;
}

std::vector<Eigen::MatrixXd> AghfPybindWrapper::get_g_value_for_sphere_obs()
{
  return g_value_for_sphere_obs;
}

std::vector<Eigen::MatrixXd>
AghfPybindWrapper::get_g_value_for_upper_and_lower()
{
  return g_value_for_upper_and_lower;
}

std::vector<Eigen::MatrixXd>
AghfPybindWrapper::get_g_value_for_input_upper_and_lower()
{
  return g_value_for_input_upper_and_lower;
}

std::vector<Eigen::MatrixXd> AghfPybindWrapper::get_g_value_for_box_obs()
{
  return g_value_for_box_obs;
}

std::vector<Eigen::MatrixXd>
AghfPybindWrapper::get_g_value_for_input_endpoint_upper_and_lower()
{
  return g_value_for_input_endpoint_upper_and_lower;
}

std::tuple<double, double, double> AghfPybindWrapper::update_L_with_ALM_phase1(
    const Eigen::Ref<VecX> &x,
    const Eigen::Ref<VecX> &xd,
    const Eigen::Ref<VecX> &mu,
    bool compute_endpoint_penalty)
    {
      if (x.size() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.size() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }

  const bool has_mu = (mu.size() > 0);
  // initialize variables
  pino::Data data = pino::Data(model);
  VecX dx_minus_FD = VecX::Zero(2 * model.nv);
  MatX G = MatX::Identity(2 * model.nv, 2 * model.nv);
  MatX H = MatX::Identity(model.nv, model.nv);
  G.topLeftCorner(model.nv, model.nv) = k_diag;

  xp1 = x.head(model.nv);
  xp2 = x.tail(model.nv);
  xdp1 = xd.head(model.nv);
  xdp2 = xd.tail(model.nv);

  double L = 0;
  double total_value = 0;
    
  // compute acceleration
  pino::aba(model, data, xp1, xp2, zero_vec);

  // compute parts of the Lagrangian
  dx_minus_FD.head(model.nv) = xdp1 - xp2;
  dx_minus_FD.tail(model.nv) = xdp2 - data.ddq;

  // compute the mass matrix and update G
  pino::crba(model, data, xp1);
  data.M.triangularView<Eigen::StrictlyLower>() =
      data.M.transpose().triangularView<Eigen::StrictlyLower>();
  H = data.M;
  G.bottomRightCorner(model.nv, model.nv) = MatX::Zero(model.nv, model.nv); 
  L = dx_minus_FD.transpose() * G * dx_minus_FD;

  if (has_mu){
  total_value = alm_penalty->compute_value_with_multipliers(x,xd,mu);
  }
  //total_value = alm_penalty->compute_value_with_multipliers(x,xd,mu);



  return std::make_tuple(L, total_value, L + total_value);
}

std::tuple<double, double, double> AghfPybindWrapper::update_L_with_ALM(
    const Eigen::Ref<VecX> &x,
    const Eigen::Ref<VecX> &xd,
    const Eigen::Ref<VecX> &mu,
    bool compute_endpoint_penalty
 )
    {
      if (x.size() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.size() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }
  // if (do_interp && mu_interp.size() == 0)
  // {
  //   throw std::invalid_argument("mu_interp must be provided when do_interp is true!");
  // }
  // initialize variables
  const bool has_mu = (mu.size() > 0);
  pino::Data data = pino::Data(model);
  VecX dx_minus_FD = VecX::Zero(2 * model.nv);
  MatX G = MatX::Identity(2 * model.nv, 2 * model.nv);
  MatX H = MatX::Identity(model.nv, model.nv);
  G.topLeftCorner(model.nv, model.nv) = k_diag;

  xp1 = x.head(model.nv);
  xp2 = x.tail(model.nv);
  xdp1 = xd.head(model.nv);
  xdp2 = xd.tail(model.nv);

  double L = 0;
  double total_value = 0;
    
  // compute acceleration
  pino::aba(model, data, xp1, xp2, zero_vec);

  // compute parts of the Lagrangian
  dx_minus_FD.head(model.nv) = xdp1 - xp2;
  dx_minus_FD.tail(model.nv) = xdp2 - data.ddq;

  // compute the mass matrix and update G
  pino::crba(model, data, xp1);
  data.M.triangularView<Eigen::StrictlyLower>() =
      data.M.transpose().triangularView<Eigen::StrictlyLower>();
  H = data.M;
  G.bottomRightCorner(model.nv, model.nv) = H * H;
  L = dx_minus_FD.transpose() * G * dx_minus_FD;

  if (has_mu){
  total_value = alm_penalty->compute_value_with_multipliers(x,xd,mu);
  }
  //total_value = alm_penalty->compute_value_with_multipliers(x,xd,mu);

  

  return std::make_tuple(L, total_value, L + total_value);
}


// x, xd, and xdd should be the full X matrix
std::tuple<double, double, double> AghfPybindWrapper::update_L_with_barrier(
    const Eigen::Ref<VecX> &x,
    const Eigen::Ref<VecX> &xd,
    bool compute_endpoint_penalty)
{
  if (x.size() != 2 * model.nv)
  {
    throw std::invalid_argument("x has wrong dimensions!");
  }
  if (xd.size() != 2 * model.nv)
  {
    throw std::invalid_argument("xd has wrong dimensions!");
  }

  // initialize variables
  pino::Data data = pino::Data(model);
  VecX dx_minus_FD = VecX::Zero(2 * model.nv);
  MatX G = MatX::Identity(2 * model.nv, 2 * model.nv);
  MatX H = MatX::Identity(model.nv, model.nv);
  G.topLeftCorner(model.nv, model.nv) = k_diag;

  xp1 = x.head(model.nv);
  xp2 = x.tail(model.nv);
  xdp1 = xd.head(model.nv);
  xdp2 = xd.tail(model.nv);

  double L = 0;
  double b = 0;

  // compute acceleration
  pino::aba(model, data, xp1, xp2, zero_vec);

  // compute parts of the Lagrangian
  dx_minus_FD.head(model.nv) = xdp1 - xp2;
  dx_minus_FD.tail(model.nv) = xdp2 - data.ddq;

  // compute the mass matrix and update G
  pino::crba(model, data, xp1);
  data.M.triangularView<Eigen::StrictlyLower>() =
      data.M.transpose().triangularView<Eigen::StrictlyLower>();
  H = data.M;
  G.bottomRightCorner(model.nv, model.nv) = H * H;
  L = dx_minus_FD.transpose() * G * dx_minus_FD;

  if (compute_endpoint_penalty)
  {
    for (size_t bid = 0; bid < activated_penalty_at_endpoint_vec.size(); bid++)
    {
      b += activated_penalty_at_endpoint_vec[bid]->compute_value(x, xd);
    }
  }
  else
  {
    for (size_t bid = 0; bid < activated_penalty_vec.size(); bid++)
    {
      b += activated_penalty_vec[bid]->compute_value(x, xd);
    }
  }

  return std::make_tuple(L, b, L + b);
}

#endif  // PYBIND_WRAPPER_CPP