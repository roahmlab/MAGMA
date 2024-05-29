#ifndef PYBIND_WRAPPER_CPP
#define PYBIND_WRAPPER_CPP

#include "PybindWrapper.h"

AghfPybindWrapper::AghfPybindWrapper(double k_val, int N_val) 
{
    k = k_val;
    N = N_val;
}

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename,
                                     double k_val,
                                     const Eigen::Ref<VecX> j_type_val,
                                     Eigen::Ref<MatX> D_ps,
                                     Eigen::Ref<MatX> D2_ps)
{
    // Initialization
    k = k_val;
    j_type = j_type_val;
    
    pino::urdf::buildModel(urdf_filename, model);

    num_ps_nodes = D_ps.rows();

    // std::cout << "num_ps_nodes" << std::endl;
    // std::cout << num_ps_nodes << std::endl;

    // // std::cout << "model.nq: " << model.nq << " model.nv: " << model.nv << std::endl;

    data = pino::Data(model);

    // define gravity explicitly
    model.gravity.linear()(2) = -9.81;

    // Define a Roy Featherstone model to compute D_dot
    Xtree.resize(model.nv);
    I.resize(model.nv);
    Xup.resize(model.nv);
    dXupdt.resize(model.nv);
    S.resize(model.nv);
    IC.resize(model.nv);
    dICdt.resize(model.nv);
    for (size_t i = 0; i < model.nv; i++) {
        int pid = i + 1;
        Xtree(i).setZero();
        Xtree(i).topLeftCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomRightCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomLeftCorner<3,3>() = -model.jointPlacements[pid].rotation().transpose() * skew(model.jointPlacements[pid].translation());

        I(i).setZero();
        Eigen::Matrix3d C = skew(model.inertias[pid].lever());
        I(i).topLeftCorner<3,3>() = model.inertias[pid].inertia().matrix() + model.inertias[pid].mass() * C * C.transpose();
        I(i).topRightCorner<3,3>() = model.inertias[pid].mass() * C;
        I(i).bottomLeftCorner<3,3>() = model.inertias[pid].mass() * C.transpose();
        I(i).bottomRightCorner<3,3>() = model.inertias[pid].mass() * Eigen::Matrix3d::Identity();
    }

    // Add other Roy Featherstone model properties to compute dD/dq and ddD/ddq
    dXupdq.resize(model.nv);
    ddXupddq.resize(model.nv);

    

    // Preallocate memory for the intermediate variables
    zero_vec = VecX::Zero(model.nv);

    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(model.nv);;
    v = VecX::Zero(model.nv);
    xdp1 = VecX::Zero(model.nv);
    xdp2 = VecX::Zero(model.nv);
    xddp1 = VecX::Zero(model.nv);
    xddp2 = VecX::Zero(model.nv);

    k_diag = MatX::Identity(model.nv, model.nv)*k;
    k_inv_diag = MatX::Identity(model.nv, model.nv)/k;

    FD_bot = VecX::Zero(model.nv);
    dFD_dq = MatX::Zero(model.nv, model.nv);
    dFD_dqd = MatX::Zero(model.nv, model.nv);

    dCbar_dq = MatX::Zero(model.nv, model.nv);
    C_bar = VecX::Zero(model.nv);
    Cbar_dot = VecX::Zero(model.nv);
    dCbar_dv = MatX::Zero(model.nv, model.nv);

    rnea_partial_dq = MatX::Zero(model.nv, model.nv);
    rnea_partial_dv = MatX::Zero(model.nv, model.nv);
    rnea_partial_da = MatX::Zero(model.nv, model.nv);

    // N_p2p3p4 = VecX::Zero(2*model.nv);

    G = MatX::Zero(2*model.nv, 2*model.nv);
    G.topLeftCorner(model.nv, model.nv) = k_diag;
    G_inv = MatX::Zero(2*model.nv, 2*model.nv);
    G_inv.topLeftCorner(model.nv, model.nv) = k_inv_diag;
    G_inv_dL_dx = VecX::Zero(2*model.nv);
    G_inv_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_d_dt_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_dLprime_dx = VecX::Zero(2*model.nv);
    G_inv_d_dt_dLprime_dxd = VecX::Zero(2*model.nv);

    //barrier stuff
    barrier_value = 1;
    d_barrier_dx = VecX::Zero(2 * model.nv);
    dd_barrier_ddx = MatX::Zero(2 * model.nv, 2 * model.nv);
    barriers_vec.clear();
    activated_barriers_vec.clear(); // for the new formulation of the constraints
    matrix_zero = Eigen::MatrixXd::Zero(model.nv, model.nv);
    vector_zero = Eigen::VectorXd::Zero(model.nv);
    barrier_deriv_and_hessian = std::make_pair(vector_zero, matrix_zero);



    D = MatX::Zero(model.nv, model.nv);
    D_dot = MatX::Zero(model.nv, model.nv);
    D_inv = MatX::Zero(model.nv, model.nv);

    //Mass Matrix Derivatives
    dD_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddD_ddq = Eigen::Tensor<double, 4>(model.nv, model.nv, model.nv, model.nv);
    dDinv_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 

    //Coriolis Derivatives
    ddC_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_dvdq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dtau_dadq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 

    //Forward Dynamics Derivatives
    ddFD_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 
    ddFD_dtaudq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_dvdq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 

    //Inverse Dynamics Derivatives
    ddID_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddID_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddID_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 
    ddID_dadq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 

    DinvTDinv = MatX::Zero(model.nv, model.nv);
    DTD = MatX::Zero(model.nv, model.nv);
    DinvTDinv_dxp1 = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dGinv_dx = Eigen::Tensor<double, 3>(2*model.nv, 2*model.nv, 2*model.nv);
    dGinv_dx.setZero();

    gamma = VecX::Zero(model.nv);
    dDdot_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dgamma_dxp1 =  MatX::Zero(model.nv, model.nv);
    D_xdp2_p_C  = VecX::Zero(model.nv);
    Ddot_xdp2_p_D_xddp2_p_Cdot = VecX::Zero(model.nv);
    D_2C_p_2D_xdp2 = VecX::Zero(model.nv);
    twoC_p_2D_xdp2 = VecX::Zero(model.nv);
    dD_dxp1_m_xdp2 = MatX::Zero(model.nv, model.nv);

    dNMT_a_dxp1 = MatX::Zero(2*model.nv, model.nv); // d/dxp1 (Ginv*d/dt (dL/dxd) )
    dNMT_a_dxp2 = MatX::Zero(2*model.nv, model.nv); // d/dxp2 (Ginv*d/dt (dL/dxd) )
    dNMT_b_dxp1 = MatX::Zero(2*model.nv, model.nv); // d/dxp1 (Ginv * (dL/dx) )
    dNMT_b_dxp2 = MatX::Zero(2*model.nv, model.nv); // d/dxp2 (Ginv * (dL/dx) )

    neg_dFD_dq_T = MatX::Zero(model.nv, model.nv);
    neg_dFD_dv_T = MatX::Zero(model.nv, model.nv);

    neg_ddFD_ddq_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    neg_ddFD_dqdv_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    neg_ddFD_ddv_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 
    neg_ddFD_dvdq_T = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); \
    
    // alpha terms
    alpha1 = VecX::Zero(model.nv);
    alpha2 = VecX::Zero(model.nv);
    dalpha_b_block = MatX::Zero(model.nv, model.nv); //dD_dq(:,:,:) * twoC_p_2D_xdp2;
    
    // GAMMA terms
    xdp2_p_FD = VecX::Zero(model.nv);
    dD_dxp1_xp2_p_FD = MatX::Zero(model.nv, model.nv);
    GAMMA = VecX::Zero(model.nv);
    ddD_ddxp1_xdp2_p_FD = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    d_GAMMA_block_temp = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); //dD_dxp1_d_FD_xp1 + ddD_ddxp1_xdp2_p_FD
    d_GAMMA_block = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); // d__dD_dxp1_xp2_p_FD__dxp1_ana_eval
    d_GAMMA_dxp1 = MatX::Zero(model.nv, model.nv);
    neg_dFD_dq = MatX::Zero(model.nv, model.nv);
    dGAMMA_dxp1 = MatX::Zero(model.nv, model.nv);
    D_xdp2_p_FD = VecX::Zero(model.nv);

    xdp1_m_xp2 = VecX::Zero(model.nv);

    d_alpha1_dxp1 = MatX::Zero(model.nv, model.nv);
    d_alpha2_dxp1 = MatX::Zero(model.nv, model.nv);
    d_alpha1_dxp2 = MatX::Zero(model.nv, model.nv);
    d_alpha2_dxp2 = MatX::Zero(model.nv, model.nv);

    two_D_dC_dxp2 = VecX::Zero(model.nv);


    dNMT_dxp1 = MatX::Zero(2*model.nv, model.nv);
    dNMT_dxp2 = MatX::Zero(2*model.nv, model.nv);
    dNMT_dxdp1 = MatX::Zero(2*model.nv, model.nv);
    dNMT_dxdp2 = MatX::Zero(2*model.nv, model.nv);
    dNMT_dxddp1 = MatX::Zero(2*model.nv, model.nv);
    dNMT_dxddp2 = MatX::Zero(2*model.nv, model.nv);

    dNMT_dx_temp = MatX::Zero(2*model.nv, 2*model.nv);
    dNMT_dx = MatX::Zero(2*model.nv, 2*model.nv);
    dNMT_dxd = MatX::Zero(2*model.nv, 2*model.nv);
    dNMT_dxdd = MatX::Zero(2*model.nv, 2*model.nv);

    dgamma_dxdp1 = MatX::Zero(model.nv, model.nv);
    dgamma_dxdp2 = MatX::Zero(model.nv, model.nv);

    dD_dxp1_I_temp = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 
    dD_dxp1_I = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);

    eye_modelnv = MatX::Identity(model.nv, model.nv);
    eye_num_ps = MatX::Identity(num_ps_nodes, num_ps_nodes);

    temp_NMT_jac = MatX::Zero(2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes);
    kron_ones = Eigen::RowVectorXd::Constant(num_ps_nodes, 1);

    NMT_jac_x = MatX::Zero(2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes);
    NMT_jac_xd = MatX::Zero(2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes);
    NMT_jac_xdd = MatX::Zero(2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes);

    jac_aps = eye_num_ps.replicate(2*model.nv, 2*model.nv);
    jac_daps =  D_ps.replicate(2*model.nv, 2*model.nv);
    jac_ddaps =  D2_ps.replicate(2*model.nv, 2*model.nv);


}

AghfPybindWrapper::AghfPybindWrapper(const std::string& urdf_filename, 
                      double k_val, 
                      const Eigen::Ref<VecX> j_type_val)
{

    // Initialization
    // k_cons = k_cons_val;
    
    // AghfPybindWrapper(urdf_filename, k_val, j_type_val);
    // Initialization
    k = k_val;
    j_type = j_type_val;
    
    pino::urdf::buildModel(urdf_filename, model);

    // // std::cout << "model.nq: " << model.nq << " model.nv: " << model.nv << std::endl;
    
    data = pino::Data(model);

    // define gravity explicitly
    model.gravity.linear()(2) = -9.81;

    // Define a Roy Featherstone model to compute D_dot
    Xtree.resize(model.nv);
    I.resize(model.nv);
    Xup.resize(model.nv);
    dXupdt.resize(model.nv);
    S.resize(model.nv);
    IC.resize(model.nv);
    dICdt.resize(model.nv);
    for (size_t i = 0; i < model.nv; i++) {
        int pid = i + 1;
        Xtree(i).setZero();
        Xtree(i).topLeftCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomRightCorner<3,3>() = model.jointPlacements[pid].rotation().transpose();
        Xtree(i).bottomLeftCorner<3,3>() = -model.jointPlacements[pid].rotation().transpose() * skew(model.jointPlacements[pid].translation());

        I(i).setZero();
        Eigen::Matrix3d C = skew(model.inertias[pid].lever());
        I(i).topLeftCorner<3,3>() = model.inertias[pid].inertia().matrix() + model.inertias[pid].mass() * C * C.transpose();
        I(i).topRightCorner<3,3>() = model.inertias[pid].mass() * C;
        I(i).bottomLeftCorner<3,3>() = model.inertias[pid].mass() * C.transpose();
        I(i).bottomRightCorner<3,3>() = model.inertias[pid].mass() * Eigen::Matrix3d::Identity();
    }

    // Preallocate memory for the intermediate variables
    zero_vec = VecX::Zero(model.nv);

    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(model.nv);
    v = VecX::Zero(model.nv);
    xdp1 = VecX::Zero(model.nv);
    xdp2 = VecX::Zero(model.nv);
    xddp1 = VecX::Zero(model.nv);
    xddp2 = VecX::Zero(model.nv);

    k_diag = MatX::Identity(model.nv, model.nv)*k;
    k_inv_diag = MatX::Identity(model.nv, model.nv)/k;

    FD_bot = VecX::Zero(model.nv);
    // tau_zero_acc = VecX::Zero(model.nv);
    dFD_dq = MatX::Zero(model.nv, model.nv);
    dFD_dqd = MatX::Zero(model.nv, model.nv);

    dCbar_dq = MatX::Zero(model.nv, model.nv);
    C_bar = VecX::Zero(model.nv);
    Cbar_dot = VecX::Zero(model.nv);
    dCbar_dv = MatX::Zero(model.nv, model.nv);

    rnea_partial_dq = MatX::Zero(model.nv, model.nv);
    rnea_partial_dv = MatX::Zero(model.nv, model.nv);
    rnea_partial_da = MatX::Zero(model.nv, model.nv);

    // N_p2p3p4 = VecX::Zero(2*model.nv);

    G = MatX::Zero(2*model.nv, 2*model.nv);
    G.topLeftCorner(model.nv, model.nv) = k_diag;
    G_inv = MatX::Zero(2*model.nv, 2*model.nv);
    G_inv.topLeftCorner(model.nv, model.nv) = k_inv_diag;
    G_inv_dL_dx = VecX::Zero(2*model.nv);
    G_inv_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_d_dt_dL_dxd = VecX::Zero(2*model.nv);
    G_inv_dLprime_dx = VecX::Zero(2*model.nv);
    G_inv_d_dt_dLprime_dxd = VecX::Zero(2*model.nv);

    barriers_vec.clear();
    activated_barriers_vec.clear(); // for the new formulation of the constraints

    //Initialize Jacobian related terms
    D = MatX::Zero(model.nv, model.nv);
    D_dot = MatX::Zero(model.nv, model.nv);
    D_inv = MatX::Zero(model.nv, model.nv);
    
    //Mass Matrix Derivatives
    dD_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddD_ddq = Eigen::Tensor<double, 4>(model.nv, model.nv, model.nv, model.nv);
    dDinv_dq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 

    //Coriolis Derivatives
    ddC_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddC_dvdq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    dtau_dadq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 

    //Forward Dynamics Derivatives
    ddFD_ddq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_ddv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);
    ddFD_dqdv = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv); 
    ddFD_dtaudq = Eigen::Tensor<double, 3>(model.nv, model.nv, model.nv);


}

//Tensor Util functions
Eigen::Tensor<double, 3> AghfPybindWrapper::TensorMatrixMult_3Dwith2D(Eigen::Ref<MatX> mat2D,
                                                                      Eigen::Tensor<double, 3>& Tensor3D,
                                                                      int Tensor_mult_dim,
                                                                      int matrix_mult_dim) 
{
    /* This function does 3D tensor - Matrix mulitplication in the following way:
        Given Tensor3D of dims (I,J,K)  and mat2D of dims (J,L) it multiplies them based on Tensor_mult_dim and matrix_mult_dim.
        e.g if Tensor_mult_dim = 1 and  matrix_mult_dim = 0 then the multiplication of 
        Tensor3D x mat2D will yield an OutputTensor3D of dims (I,L,K)
        where each individual matrix multiplication would be of the form Tensor3D(:,:,idx)*mat2D which is (I,J) * (J,L) multiplication*/

    if (matrix_mult_dim > 1 || Tensor_mult_dim > 2) {
        throw std::invalid_argument("Invalid tensor multiplication indices. The input mutliplication dimsension exceeds the size of the tensor or matrix");
    }
       
    //convert mat2D to a 2D tensor for contraction
    Eigen::TensorMap<Eigen::Tensor<double, 2>> mat2D_tensor(mat2D.data(), mat2D.rows(), mat2D.cols());
    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {Eigen::IndexPair<int>(Tensor_mult_dim, matrix_mult_dim)}; // Define the contraction mapping.
    Eigen::Tensor<double, 3> OutputTensor3D_temp = Tensor3D.contract(mat2D_tensor, contract_dims); // Tensor3D (I,J,K) x mat2D (J,L) = OutputTensor3D (I,K,L)

    Eigen::array<int, 3> shuffle_dims = {0, 2, 1}; // Define the permutation dimensions
    Eigen::Tensor<double, 3> OutputTensor3D = OutputTensor3D_temp.shuffle(shuffle_dims); // permute dimensions to get the tensor arranged in the right order (I,L,K)

    return OutputTensor3D;

}

Eigen::Tensor<double, 3> AghfPybindWrapper::TensorMatrixMult_2Dwith3D(Eigen::Ref<MatX> mat2D,
                                                                      Eigen::Tensor<double, 3>& Tensor3D,
                                                                      int Tensor_mult_dim,
                                                                      int matrix_mult_dim) 
{
   //TEST CASES
   
    /* This function does Matrix - 3D tensor mulitplication in the following way:
        Given mat2D of dims (I,J)  and Tensor3D of dims (J,K,L) it multiplies them based on Tensor_mult_dim and matrix_mult_dim.
        e.g if Tensor_mult_dim = 0 and  matrix_mult_dim = 1 then the multiplication of 
        mat2D x Tensor3D will yield an OutputTensor3D of dims (I,K,L)
        where each individual matrix multiplication would be of the form mat2D * Tensor3D(:,:,idx) which is (I,J) * (J,k) multiplication*/

    if (matrix_mult_dim > 1 || Tensor_mult_dim > 2) {
        throw std::invalid_argument("Invalid tensor multiplication indices. The input mutliplication dimsension exceeds the size of the tensor or matrix");
    }
       
    //convert mat2D to a 2D tensor for contraction
    Eigen::TensorMap<Eigen::Tensor<double, 2>> mat2D_tensor(mat2D.data(), mat2D.rows(), mat2D.cols());
    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {Eigen::IndexPair<int>(matrix_mult_dim, Tensor_mult_dim)}; // Define the contraction mapping.
    Eigen::Tensor<double, 3> OutputTensor3D = mat2D_tensor.contract(Tensor3D, contract_dims); // Tensor3D (I,J,K) x mat2D (J,L) = OutputTensor3D (I,K,L)
    
    return OutputTensor3D;

}

Eigen::MatrixXd AghfPybindWrapper::TensorVectorMult_3Dwith1D(Eigen::Ref<VecX> vec1D,
                                                             Eigen::Tensor<double, 3>& Tensor3D,
                                                             int Tensor_mult_dim)
{
    /* This function does 3D tensor - Vector mulitplication and returns a matrix in the following way:
        Given Tensor3D of dims (I,J,K)  and vec1D of dims (J) it multiplies them based on Tensor_mult_dim and the only dimension in the vector.
        e.g if Tensor_mult_dim = 1 then the multiplication of Tensor3D x vec1D will yield an OutputTensor2D of dims (I,K)
        where each individual matrix-vector multiplication would be of the form Tensor3D(:,:,idx)*vec1D which is (I,J) * (J) multiplication*/

    if (Tensor_mult_dim > 2) {
        throw std::invalid_argument("Invalid tensor multiplication indices. The input mutliplication dimsension exceeds the size of the tensor ");
    }

    // std::cout << "inside TensorVectorMult_3Dwith1D" << std::endl;

    //convert vec1D to a 1D tensor for contraction
    Eigen::TensorMap<Eigen::Tensor<double, 1>> vec1D_tensor(vec1D.data(), vec1D.size());
    // std::cout << "g1" << std::endl;

    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {Eigen::IndexPair<int>(Tensor_mult_dim, 0)}; // Define the contraction mapping.

    // std::cout << "g2" << std::endl;

    // std::cout << "Tensor3D dimensions: " << Tensor3D.dimensions() << std::endl;
    // std::cout << "vec1D_tensor: " << vec1D_tensor << std::endl;
    // std::cout << "Tensor_mult_dim: " << Tensor_mult_dim << std::endl;

    Eigen::Tensor<double, 2> OutputTensor2D_temp = Tensor3D.contract(vec1D_tensor, contract_dims); // for TensTensor_mult_dim = 1, Tensor3D (I,J,K) x mat2D (J) = OutputTensor3D (I,K)

    // std::cout << "OutputTensor2D_temp dimensions: " << OutputTensor2D_temp.dimensions() << std::endl;

    Eigen::Map<Eigen::MatrixXd> OutputTensor2D(OutputTensor2D_temp.data(), Tensor3D.dimension(0), Tensor3D.dimension(1)); //convert 2D tensor to a matrix

    // std::cout << "OutputTensor2D: " << OutputTensor2D << std::endl;

    return OutputTensor2D;

}


//AGHF functions
void AghfPybindWrapper::set_activated_obstacles(const py::array_t<double> obstaclesInfo_inp,
                                                const double c_cons_inp,
                                                const double k_cons_inp) {
    py::buffer_info info = obstaclesInfo_inp.request();

    if (info.ndim != 2) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    if (info.shape[1] != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
    }

    MatX obstaclesInfo = MatX::Map((double*)info.ptr, info.shape[0], info.shape[1]);

    activated_barriers_vec.push_back(std::make_unique<ActivatedSphereAvoidanceBarrier>(model,
                                                                             data,
                                                                             k_cons_inp,
                                                                             c_cons_inp, 
                                                                             obstaclesInfo));
}

void AghfPybindWrapper::set_obstacles(const py::array_t<double> obstaclesInfo_inp,
                                      const double tau) {
    py::buffer_info info = obstaclesInfo_inp.request();

    if (info.ndim != 2) {
        throw std::invalid_argument("obstaclesInfo has wrong row dimensions!");
    }

    if (info.shape[1] != 4) {
        throw std::invalid_argument("obstaclesInfo has wrong column dimensions!");
    }

    if (tau <= 0) {
        throw std::invalid_argument("tau must be positive!");
    }

    MatX obstaclesInfo = MatX::Map((double*)info.ptr, info.shape[0], info.shape[1]);

    barriers_vec.push_back(std::make_unique<SphereObstacleAvoidanceBarrier>(model, 
                                                                            data, 
                                                                            tau, 
                                                                            obstaclesInfo));
}

void AghfPybindWrapper::set_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                                         const Eigen::Ref<VecX> stateLimitsUpper_inp,
                                         const double tau) {
    if (stateLimitsLower_inp.size() != model.nq + model.nv || 
        stateLimitsUpper_inp.size() != model.nq + model.nv) {
        throw std::invalid_argument("lower state limits or upper state limits has wrong dimensions!");
    }

    if (tau <= 0) {
        throw std::invalid_argument("tau must be positive!");
    }

    barriers_vec.push_back(std::make_unique<StateLimitsBarrier>(stateLimitsLower_inp, 
                                                                stateLimitsUpper_inp, 
                                                                tau));
}

void AghfPybindWrapper::set_activated_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                                                   const Eigen::Ref<VecX> stateLimitsUpper_inp,
                                                   const double c_cons_inp,
                                                   const double k_cons_inp) {
    if (stateLimitsLower_inp.size() != model.nq + model.nv || 
        stateLimitsUpper_inp.size() != model.nq + model.nv) {
        // // std::cout << "size lower limit: " << stateLimitsLower_inp.size() << " size upper inp: " << stateLimitsUpper_inp.size() << std::endl;
        // // std::cout << "model.nq: " << model.nq << " model.nv: " << model.nv << std::endl;
        throw std::invalid_argument("lower state limits or upper state limits has wrong dimensions!");
    }

    if (c_cons_inp <= 0) {
        throw std::invalid_argument("c_cons_inp must be positive!");
    }

    if (k_cons_inp <= 0) {
        throw std::invalid_argument("k_cons_inp must be positive!");
    }

    // print state limits, c_cons_inp and k_cons_inp
    // // std::cout << "stateLimitsLower_inp: " << stateLimitsLower_inp.transpose() << std::endl;
    // // std::cout << "stateLimitsUpper_inp: " << stateLimitsUpper_inp.transpose() << std::endl;
    // // std::cout << "c_cons_inp: " << c_cons_inp << std::endl;
    // // std::cout << "k_cons_inp: " << k_cons_inp << std::endl;



    // lower limit on the state
    activated_barriers_vec.push_back(std::make_unique<ActivatedStateLimitsBarrier>(stateLimitsLower_inp,
                                                                         c_cons_inp,
                                                                         k_cons_inp));

    // upper limit on the state
    activated_barriers_vec.push_back(std::make_unique<ActivatedStateLimitsBarrier>(stateLimitsUpper_inp,
                                                                         c_cons_inp,
                                                                         k_cons_inp));                                                       
}

void AghfPybindWrapper::update_D_D_dot(const Eigen::Ref<VecX> q,
                                       const Eigen::Ref<VecX> v)
{
    Matrix6 XJ, dXJdq;
    for (size_t j = 0; j < model.nv; j++) {
        jcalc(XJ, dXJdq, S(j), j_type(j), q(j), v(j));
        Xup(j) = XJ * Xtree(j);
        dXupdt(j) = dXJdq * Xtree(j);
    }

    IC = I;
    for (size_t j = 0; j < model.nv; j++) {
        dICdt(j).setZero();
    }

    for (int j = model.nv - 1; j >= 0; j--) {
        if (model.parents[j] >= 0 && model.parents[j] != j) {
            IC(model.parents[j]) += Xup(j).transpose() * IC(j) * Xup(j);
            dICdt(model.parents[j]) += Xup(j).transpose() * IC(j) * dXupdt(j) + 
                                       Xup(j).transpose() * dICdt(j) * Xup(j) + 
                                       dXupdt(j).transpose() * IC(j) * Xup(j);
        }
    }

    for (size_t j = 0; j < model.nv; j++) {
        Vector6 fh = IC(j) * S(j);
        Vector6 dfhdt = dICdt(j) * S(j);

        D(j, j) = S(j).transpose() * fh;
        D_dot(j, j) = S(j).transpose() * dfhdt;

        size_t k = j;
        while (model.parents[k] >= 0 && model.parents[k] != k) {
            dfhdt = dXupdt(k).transpose() * fh + Xup(k).transpose() * dfhdt;
            fh = Xup(k).transpose() * fh;
            k = model.parents[k];
            D(j, k) = S(j).transpose() * fh;
            D(k, j) = D(j, k);
            D_dot(j, k) = S(j).transpose() * dfhdt;
            D_dot(k, j) = D_dot(j, k);
        }
    }
}

void AghfPybindWrapper::get_D_partials(const Eigen::Ref<VecX> q, 
                                       const Eigen::Ref<VecX> v,
                                       Eigen::Ref<MatX> D,
                                       Eigen::Ref<MatX> D_dot,
                                       Eigen::Tensor<double, 3>& dD_dq,
                                       Eigen::Tensor<double, 4>& ddD_ddq)
{
    // std::cout << "Just got inside the D_partials function" << std::endl;
    Matrix6 XJ, dXJdq, ddXJddq; // Derivatives of joint transforms
    for (size_t j = 0; j < model.nv; j++) {
        d_jcalc(XJ, dXJdq, ddXJddq, S(j), j_type(j), q(j));
        Xup(j) = XJ * Xtree(j);
        dXupdq(j) = dXJdq * Xtree(j);
        ddXupddq(j) = ddXJddq * Xtree(j);
    }

    // Set composite interia to be urdf inertia
    IC = I;

    // std::cout << "Just set composite inertia" << std::endl;

    // Resize the dICdq and ddICddq Arrays to have 'model.nv' elements
    dICdq.resize(model.nv);
    ddICddq.resize(model.nv);

    for (size_t j = 0; j < model.nv; j++) {
        dICdq(j) = Eigen::Tensor<double,3> (6,6,model.nv);
        ddICddq(j) = Eigen::Tensor<double,4> (6,6,model.nv,model.nv);
        dICdq(j).setZero();
        ddICddq(j).setZero();
    }

    //Initialize temporary matrices and tensors that will be overwritten during recursion
    Eigen::Tensor<double, 2> dICdq_ii_jj_tens(6,6);
    Eigen::MatrixXd dICdq_parent_ii_jj = Eigen::MatrixXd::Zero(6, 6);
    Eigen::Tensor<double, 2> ddICddq_ii_k1_k2_tens(6,6);
    Eigen::MatrixXd ddICddq_parent_ii_k1_k2 = Eigen::MatrixXd::Zero(6, 6);
    
    //Calculate composite inertia and its derivatives recursively
    for (int ii = model.nv - 1; ii >= 0; ii--) {
        if (model.parents[ii] >= 0 && model.parents[ii] != ii) {
            IC(model.parents[ii]) += Xup(ii).transpose() * IC(ii) * Xup(ii);
            
            // Compute first derivative of composite inertia
            for (int jj = model.nv - 1; jj >= 0; jj--) {
                // convert necessary tensors to matrix for multiplication
                // std::cout << "About to chip" << std::endl;
                // std::cout << "dICdq(:,:,1)" << std::endl;
                // std::cout << dICdq(ii) << std::endl;
                // std::cout << dICdq(ii).chip<2>(0) << std::endl;
                // std::cout << dICdq(ii).dimensions() << std::endl;
                // std::cout << "ii: " << ii << "jj: " << jj << std::endl;
                dICdq_ii_jj_tens = dICdq(ii).chip<2>(jj); //equivalent to matlab dICdq(:,:,jj)
                // std::cout << "after chip!" << std::endl;
                Eigen::Map<Eigen::MatrixXd> dICdq_ii_jj(dICdq_ii_jj_tens.data(), 6, 6);

                // Compute dICdq recursively
                if (ii == jj) {
                    dICdq_parent_ii_jj = dXupdq(ii).transpose() * IC(ii) * Xup(ii) +
                                         Xup(ii).transpose() * dICdq_ii_jj * Xup(ii) +
                                         Xup(ii).transpose() * IC(ii) * dXupdq(ii);

                } else{
                    dICdq_parent_ii_jj = Xup(ii).transpose() * dICdq_ii_jj * Xup(ii);
                }

                // std::cout << "after matrix mult" << std::endl;
                //Map matrix back to tensor for each links contribution to be added to the derivative of composite inertia tensor
                Eigen::TensorMap<Eigen::Tensor<const double, 2>> dICdq_parent_ii_jj_tensor(dICdq_parent_ii_jj.data(), 6, 6);

                dICdq(model.parents[ii]).chip<2>(jj) += dICdq_parent_ii_jj_tensor;
            }

            /*#######################################################################*/
            // Compute second derivative of composite inertia
            for (int k1 = model.nv - 1; k1 >= 0; k1--)  {
                for (int k2 = model.nv -1; k2 >= k1; k2--) {
                    //Convert indexed tensors to matrices for easy matrix multiplication
                    ddICddq_ii_k1_k2_tens = ddICddq(ii).chip<3>(k2).chip<2>(k1); //equivalent to matlab ddICddq(:,:,k1,k2)
                    Eigen::Map<Eigen::MatrixXd> ddICddq_ii_k1_k2(ddICddq_ii_k1_k2_tens.data(), 6, 6);
                

                    // Compute ddICddq recursively
                    if (k1 == k2) {
                        if (k1 == ii) {
                            //Convert indexed tensors to matrices for easy matrix multiplication
                            dICdq_ii_jj_tens = dICdq(ii).chip<2>(k2); //equivalent to matlab dICdq(:,:,k2)
                            Eigen::Map<Eigen::MatrixXd> dICdq_ii_k2(dICdq_ii_jj_tens.data(), 6, 6);

                            ddICddq_parent_ii_k1_k2 = ddXupddq(ii).transpose() * IC(ii) * Xup(ii) +         // ddXupddq{i}'*IC{i}*Xup{i}
                                                      dXupdq(ii).transpose() * dICdq_ii_k2 * Xup(ii) +      // dXupdq{i}'*dICdq{i}(:,:,k2)*Xup{i}   
                                                      dXupdq(ii).transpose() * IC(ii) * dXupdq(ii) +        // dXupdq{i}'*IC{i}*dXupdq{i}
                                                      dXupdq(ii).transpose() * dICdq_ii_k2 * Xup(ii) +      // dXupdq{i}'*dICdq{i}(:,:,k1)*Xup{i} (since k1=k2 just use k2 version)
                                                      Xup(ii).transpose() * ddICddq_ii_k1_k2 * Xup(ii) +    // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}   
                                                      Xup(ii).transpose() * dICdq_ii_k2 * dXupdq(ii) +      // Xup{i}'*dICdq{i}(:,:,k1)*dXupdq{i} (since k1=k2 just use k2 version)
                                                      dXupdq(ii).transpose() * IC(ii) * dXupdq(ii) +        // dXupdq{i}'*IC{i}*dXupdq{i}
                                                      Xup(ii).transpose() * dICdq_ii_k2 * dXupdq(ii) +      // Xup{i}'*dICdq{i}(:,:,k2)*dXupdq{i}
                                                      Xup(ii).transpose() * IC(ii) * ddXupddq(ii);          // Xup{i}'*IC{i}*ddXupddq{i}
                        } else{
                            ddICddq_parent_ii_k1_k2 = Xup(ii).transpose() * ddICddq_ii_k1_k2 * Xup(ii);     // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                        }

                        //Map matrix back to tensor for each links contribution to be added to the double derivative of composite inertia tensor
                        Eigen::TensorMap<Eigen::Tensor<const double, 2>> ddICddq_parent_ii_k1_k2_tensor(ddICddq_parent_ii_k1_k2.data(), 6, 6);
                        ddICddq(model.parents[ii]).chip<3>(k2).chip<2>(k1) += ddICddq_parent_ii_k1_k2_tensor;

                    } else{
                        if (k1 == ii) {
                            //Convert indexed tensors to matrices for easy matrix multiplication
                            dICdq_ii_jj_tens = dICdq(ii).chip<2>(k2); //equivalent to matlab dICdq(:,:,k2)
                            Eigen::Map<Eigen::MatrixXd> dICdq_ii_k2(dICdq_ii_jj_tens.data(), 6, 6);

                            ddICddq_parent_ii_k1_k2 = dXupdq(ii).transpose() * dICdq_ii_k2 * Xup(ii) +           // dXupdq{i}'*dICdq{i}(:,:,k2)*Xup{i}
                                                      Xup(ii).transpose() * ddICddq_ii_k1_k2 * Xup(ii) +         // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                                                      Xup(ii).transpose() * dICdq_ii_k2 * dXupdq(ii);            // Xup{i}'*dICdq{i}(:,:,k2)*dXupdq{i}

                        } else{
                            if (k2 == ii) {
                                dICdq_ii_jj_tens = dICdq(ii).chip<2>(k1); //equivalent to matlab dICdq(:,:,k1)
                                Eigen::Map<Eigen::MatrixXd> dICdq_ii_k1(dICdq_ii_jj_tens.data(), 6, 6);
                                ddICddq_parent_ii_k1_k2 = dXupdq(ii).transpose() * dICdq_ii_k1 * Xup(ii) +           // dXupdq{i}'*dICdq{i}(:,:,k1)*Xup{i}
                                                          Xup(ii).transpose() * ddICddq_ii_k1_k2 * Xup(ii) +         // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                                                          Xup(ii).transpose() * dICdq_ii_k1 * dXupdq(ii);            // Xup{i}'*dICdq{i}(:,:,k1)*dXupdq{i}
                            } else{
                                ddICddq_parent_ii_k1_k2 = Xup(ii).transpose() * ddICddq_ii_k1_k2 * Xup(ii);          // Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i}
                            }

                            //Map matrix back to tensor for each links contribution to be added to the double derivative of composite inertia tensor
                            Eigen::TensorMap<Eigen::Tensor<const double, 2>> ddICddq_parent_ii_k1_k2_tensor(ddICddq_parent_ii_k1_k2.data(), 6, 6);
                            ddICddq(model.parents[ii]).chip<3>(k2).chip<2>(k1) += ddICddq_parent_ii_k1_k2_tensor;

                            //Since the tensor is symmetric assign the values to the other side
                            ddICddq(model.parents[ii]).chip<3>(k1).chip<2>(k2) = ddICddq(model.parents[ii]).chip<3>(k2).chip<2>(k1);
                        }
                    }
                }
            }             
        }
    
    }



    //Initialize matrices and tensors to be used in the next stage
    Eigen::MatrixXd dfhdq = Eigen::MatrixXd::Zero(6, model.nv);
    Eigen::Tensor<double, 3> ddfhddq(6, model.nv, model.nv);
    Eigen::Tensor<double, 2> dfhdq_tensor(6,model.nv);
    dfhdq_tensor.setZero();
    ddfhddq.setZero();

    //initialize temporary objects for subsequent use
    Eigen::Tensor<double, 1> ddfhddq_ii_k1_k2_tensor(6);

    /*Recursively calculate spatial forces and compute the mass matrix and its derivatives*/
    for (size_t ii = 0; ii < model.nv; ii++) {
        // Recursively calculate spatial forces and compute the diagonal terms of the mass matrix and its derivatives
        Vector6 fh = IC(ii) * S(ii);
        D(ii, ii) = S(ii).transpose() * fh;

        /*Compute dfhdq using eigens tensor contraction to avoid a for loop*/ 
        // Define the contraction mapping.
        Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {Eigen::IndexPair<int>(1, 0)};

        //convert S(ii) to a 1D tensor for contraction
        Eigen::TensorMap<Eigen::Tensor<double, 1>> S_ii_tensor(S(ii).data(), 6);

        // batched matrix-vector multiplication using the contract function
        
        
        dfhdq_tensor = dICdq(ii).contract(S_ii_tensor,contract_dims);
        Eigen::Map<Eigen::MatrixXd> dfhdq(dfhdq_tensor.data(), 6, model.nv);

        // batched matrix-vector multiplication using the contract function
        ddfhddq = ddICddq(ii).contract(S_ii_tensor,contract_dims);

        // Populate diagonal terms of the mass matrix first derivative
         for (int k = 0; k < model.nv; k++) {
            dD_dq(ii,ii,k) = S(ii).transpose() * dfhdq.col(k);
         }

         // Populate diagonal terms of the mass matrix second derivative
         for (int k1 = 0; k1 < model.nv; k1++) {
            for (int k2 = 0; k2 <= k1; k2++) {
                ddfhddq_ii_k1_k2_tensor = ddfhddq.chip<2>(k2).chip<1>(k1);
                Eigen::Map<Eigen::VectorXd> ddfhddq_ii_k1_k2(ddfhddq_ii_k1_k2_tensor.data(), 6);
                ddD_ddq(ii,ii,k1,k2) = S(ii).transpose() * ddfhddq_ii_k1_k2;

                if (k1 != k2) {
                    ddD_ddq(ii,ii,k2,k1) = ddD_ddq(ii,ii,k1,k2);
                }
            }
         }
         
        int jj = ii;

        while (model.parents[jj] >= 0 && model.parents[jj] != jj) {
            // Backwards pass to recursively calculate spatial forces for the off-diagonal terms of the mass matrix and its derivatives
            for (int k1 = model.nv - 1; k1 >= 0; k1--)  {
                for (int k2 = model.nv -1; k2 >= k1; k2--) {

                    //Convert indexed tensors to vectors for easy matrix multiplication
                    ddfhddq_ii_k1_k2_tensor = ddfhddq.chip<2>(k2).chip<1>(k1); //equivalent to matlab ddfhddq(:,k1,k2)
                    Eigen::Map<Eigen::VectorXd> ddfhddq_ii_k1_k2(ddfhddq_ii_k1_k2_tensor.data(), 6);
                
                    // Compute ddfhddq recursively
                    if (k1 == k2) {
                        if (k1 == jj) {
                            ddfhddq_ii_k1_k2 = ddXupddq(jj).transpose() * fh  +               // ddXupddq{j}' * fh
                                               dXupdq(jj).transpose() * dfhdq.col(k2)  +      // dXupdq{j}' * dfhdq(:,k2)
                                               dXupdq(jj).transpose() * dfhdq.col(k1)  +      // dXupdq{j}' * dfhdq(:,k2)
                                               Xup(jj).transpose() * ddfhddq_ii_k1_k2;        // Xup{j}' * ddfhddq(:,k1,k2)
                        } else{
                            ddfhddq_ii_k1_k2 = Xup(jj).transpose() * ddfhddq_ii_k1_k2;        // Xup{j}' * ddfhddq(:,k1,k2)
                        }

                        //Map matrix back to tensor for each links contribution to be added to the double derivative of spatial force
                        Eigen::TensorMap<Eigen::Tensor<const double, 1>> ddfhddq_ii_k1_k2_tensor(ddfhddq_ii_k1_k2.data(), 6);
                        ddfhddq.chip<2>(k2).chip<1>(k1) = ddfhddq_ii_k1_k2_tensor;

                    } else{
                        if (k1 == jj) {
                            ddfhddq_ii_k1_k2 = dXupdq(jj).transpose() * dfhdq.col(k2) +         // dXupdq{j}' * dfhdq(:,k2)
                                               Xup(jj).transpose() * ddfhddq_ii_k1_k2;          // Xup{j}' * ddfhddq(:,k1,k2)

                        } else{
                            if (k2 == jj) {
                                ddfhddq_ii_k1_k2 =  dXupdq(jj).transpose() * dfhdq.col(k1) +    // dXupdq{j}' * dfhdq(:,k1)
                                                    Xup(jj).transpose() * ddfhddq_ii_k1_k2;     // Xup{j}' * ddfhddq(:,k1,k2)
                            } else{
                                ddfhddq_ii_k1_k2 = Xup(jj).transpose() * ddfhddq_ii_k1_k2;      // Xup{j}' * ddfhddq(:,k1,k2)
                            }

                            //Map matrix back to tensor for each links contribution to be added to the double derivative of spatial force
                            Eigen::TensorMap<Eigen::Tensor<const double, 1>> ddfhddq_ii_k1_k2_tensor(ddfhddq_ii_k1_k2.data(), 6);
                            ddfhddq.chip<2>(k2).chip<1>(k1) = ddfhddq_ii_k1_k2_tensor;

                            //Since the tensor is symmetric assign the values to the other side
                            ddfhddq.chip<2>(k1).chip<1>(k2) = ddfhddq.chip<2>(k2).chip<1>(k1);
                        }
                    }
                }
            }

            for (int k = 0; k < model.nv; k++) {
                if (k==jj){
                    dfhdq.col(k) = dXupdq(jj).transpose() * fh + Xup(jj).transpose() * dfhdq.col(k);
                } else{
                    dfhdq.col(k) = Xup(jj).transpose() * dfhdq.col(k);
                }
                

            }

            
            // std::cout << "dfhdq" << std::endl;
            // std::cout << dfhdq << std::endl;

            fh = Xup(jj).transpose() * fh;
            jj = model.parents[jj];

            //Compute mass matrix off diagonal terms
            D(jj, ii) = S(jj).transpose() * fh;
            D(ii, jj) = D(jj, ii);

            //Compute derivative of mass matrix off-diagonal terms
            for (int k = 0; k < model.nv; k++) {
                dD_dq(ii,jj,k) = S(jj).transpose() * dfhdq.col(k);
                dD_dq(jj,ii,k) = dD_dq(ii,jj,k);
            }

            for (int idx = 0; idx < model.nv; idx++){
                // std::cout << "dD_dq(:,:," << idx << ")" << std::endl;
                // std::cout << dD_dq.chip<2>(idx) << std::endl;
            }


            // Populate off-diagonal terms of the mass matrix double derivative
            for (int k1 = 0; k1 < model.nv; k1++) {
                for (int k2 = 0; k2 <= k1; k2++) {
                    ddfhddq_ii_k1_k2_tensor = ddfhddq.chip<2>(k2).chip<1>(k1);
                    Eigen::Map<Eigen::VectorXd> ddfhddq_ii_k1_k2(ddfhddq_ii_k1_k2_tensor.data(), 6);
                    
                    ddD_ddq(ii,jj,k1,k2) = S(ii).transpose() * ddfhddq_ii_k1_k2;
                    ddD_ddq(jj,ii,k1,k2) = ddD_ddq(ii,jj,k1,k2);

                    if (k1 != k2) {
                        ddD_ddq(ii,jj,k2,k1) = ddD_ddq(ii,jj,k1,k2);
                        ddD_ddq(jj,ii,k2,k1) = ddD_ddq(jj,ii,k1,k2);
                    }
                }
            }

            // for (int idx = 0; idx < model.nv; idx++){
                // std::cout << "ddD_ddq(:,:," << idx << ")" << std::endl;
                // std::cout << ddD_ddq.chip<2>(idx) << std::endl;
            // }

        }
    }

    // std::cout << "Here at the D_dot computation" << std::endl;
    // Get D_dot
    D_dot = MatX::Zero(model.nv, model.nv);
    Eigen::Tensor<double, 2> dD_dq_ii_tensor(model.nv,model.nv);
    for(int ii = 0; ii < model.nv; ii++) {
        dD_dq_ii_tensor = dD_dq.chip<2>(ii);
        Eigen::Map<Eigen::MatrixXd> dD_dq_ii(dD_dq_ii_tensor.data(), model.nv, model.nv);
        D_dot += dD_dq_ii * v(ii);
    }
    
}

void AghfPybindWrapper::ABA_double_derivs(Eigen::Ref<MatX> dFD_dq,
                                       Eigen::Ref<MatX> dFD_dqd,
                                       Eigen::Ref<MatX> D_inv,
                                       Eigen::Tensor<double, 3>& ddID_ddq,
                                       Eigen::Tensor<double, 3>& ddID_ddv,
                                       Eigen::Tensor<double, 3>& ddID_dqdv,
                                       Eigen::Tensor<double, 3>& dD_dq,
                                       Eigen::Tensor<double, 3>& ddFD_ddq,
                                       Eigen::Tensor<double, 3>& ddFD_ddv,
                                       Eigen::Tensor<double, 3>& ddFD_dqdv,
                                       Eigen::Tensor<double, 3>& ddFD_dtaudq)
{
    // Adapted from code implementation of Second order derivatives of FD (Singh & Wensing)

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

    Eigen::MatrixXd term_in(model.nv, 4 * model.nv * model.nv);  // For DMM
    Eigen::MatrixXd term_out(model.nv, 4 * model.nv * model.nv); // For DMM
    Eigen::MatrixXd mat_in_id_fo_aza(model.nv, 3 * model.nv);

    //--- For models N<30------------------//
    // Inner term Compute using DTM (or DMM)
    if (model.nv <= 30) {
        for (int u = 0; u < model.nv; u++) {
            pino::get_mat_from_tens3_v1(dD_dq, mat1, model.nv, u);
            for (int w = 0; w < model.nv; w++) {
                pino::get_mat_from_tens3_v1(dD_dq, mat2, model.nv, w);
                vec1 = mat1 * dFD_dq.col(w);
                vec2 = mat2 * dFD_dqd.col(u);
                pino::hess_assign(prodq, vec1, 0, u, w, 1, model.nv); // slicing a vector in
                pino::hess_assign(prodv, vec2, 0, w, u, 1, model.nv); // slicing a vector in
            }
            mat3.noalias() = mat1 * D_inv;
            pino::hess_assign_fd2(prodqdd, mat3, model.nv, u);
        }
    }
    //--- For models N>30------------------//// Used for ATLAS and talos_full_v2
    // Inner term Compute using IDFOZA
    // else {
    //     mat_in_id_fo_aza << dFD_dq, dFD_dqd, D_inv; // concatenating FO partial of FD wrt q and qdot
    //     for (int ii = 0; ii < 3 * model.nv; ii++) {
    //         pino::computeID_FO_AZA(model, data, q, v, mat_in_id_fo_aza.col(ii), mat_out);
    //         if (ii < model.nv) {
    //             pino::hess_assign_fd_v1(prodq, mat_out, model.nv, ii);
    //         } else if (ii >= model.nv && ii < 2 * model.nv) {
    //             pino::hess_assign_fd_v1(prodv, mat_out, model.nv, ii - model.nv);
    //         } else {
    //             pino::hess_assign_fd_v1(prodqdd, mat_out, model.nv, ii - 2 * model.nv);
    //         }
    //     }
    // }

     // Inner term addition using single loop- overall cheaper than double loop inner-term add
    for (int u = 0; u < model.nv; u++) {
        pino::get_mat_from_tens3_v1(ddID_ddq, mat1, model.nv, u); // changed
        pino::get_mat_from_tens2(prodq, mat2, model.nv, u);
        pino::get_mat_from_tens3_v1(prodq, mat3, model.nv, u);
        mat1 += mat2 + mat3;

        term_in.middleCols(4 * u * model.nv, model.nv) = mat1;
        // partial w.r.t v
        pino::get_mat_from_tens3_v1(ddID_ddv, mat2, model.nv, u); // changed
        term_in.middleCols((4 * u + 1) * model.nv, model.nv) = mat2;
        // partial w.r.t q/v
        pino::get_mat_from_tens3_v1(ddID_dqdv, mat3, model.nv, u); // changed
        pino::get_mat_from_tens3_v1(prodv, mat2, model.nv, u);
        mat3 += mat2;
        term_in.middleCols((4 * u + 2) * model.nv, model.nv) = mat3;
        // partial w.r.t tau/q
        pino::get_mat_from_tens2(prodqdd, mat1, model.nv, u); // changed
        term_in.middleCols((4 * u + 3) * model.nv, model.nv) = mat1;
    }
    // outer term compute using DTM
    term_out = -D_inv * term_in; // DMM here with -D_inv

    // final assign using double loop- overall cheaper than single loop assign
    for (int u = 0; u < model.nv; u++) {
        for (int w = 0; w < model.nv; w++) {
            pino::hess_assign(ddFD_ddq, term_out.col(4 * u * model.nv + w), 0, w, u, 1, model.nv);
            pino::hess_assign(ddFD_ddv, term_out.col((4 * u + 1) * model.nv + w), 0, w, u, 1, model.nv);
            pino::hess_assign(ddFD_dqdv, term_out.col((4 * u + 2) * model.nv + w), 0, w, u, 1, model.nv);
            pino::hess_assign(ddFD_dtaudq, term_out.col((4 * u + 3) * model.nv + w), 0, w, u, 1, model.nv);
        }
    }

}

void AghfPybindWrapper::get_DTD_terms(Eigen::Ref<MatX> D,
                                      Eigen::Ref<MatX> D_inv,
                                      Eigen::Tensor<double, 3>& dDinv_dq,
                                      Eigen::Ref<MatX> DTD,
                                      Eigen::Ref<MatX> DinvTDinv,
                                      Eigen::Tensor<double, 3>& DinvTDinv_dxp1) 
{

    DTD = D.transpose() * D;
    DinvTDinv = D_inv.transpose() * D_inv;

    DinvTDinv_dxp1 = TensorMatrixMult_3Dwith2D(D_inv, dDinv_dq, 1, 0) + 
                     TensorMatrixMult_2Dwith3D(D_inv, dDinv_dq, 0, 1);

}


// void AghfPybindWrapper::update_L_barr(const Eigen::Ref<MatX> x, 
//                                  const Eigen::Ref<MatX> xd, 
//                                  const Eigen::Ref<MatX> xdd, 
//                                  const int num_samples,
//                                  Eigen::Ref<VecX> L_barr)
// {
//     if (x.rows() != num_samples || x.cols() != 2*model.nv) {
//         throw std::invalid_argument("x has wrong dimensions!");
//     }
//     if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
//         throw std::invalid_argument("xd has wrong dimensions!");
//     }
//     if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
//         throw std::invalid_argument("xdd has wrong dimensions!");
//     }
//     if (L_barr.rows() != num_samples) {
//         throw std::invalid_argument("L_barr has wrong dimensions!");
//     }

//     for (size_t i = 0; i < num_samples; i++) {
//         // get x information at each sample
//         q = x.row(i).head(model.nv);
//         v = x.row(i).tail(model.nv);
//         xdp1 = xd.row(i).head(model.nv);
//         xdp2 = xd.row(i).tail(model.nv);
//         xddp1 = xdd.row(i).head(model.nv);
//         xddp2 = xdd.row(i).tail(model.nv);

//         // compute inertia matrix related terms (D and D_dot)
//         update_D_D_dot(q, xdp1);

//         // compute generalized forces related terms (Coriolis, centrifugal, gravity)
//         pino::computeABADerivatives(model, data, q, v, zero_vec, 
//                                     dFD_dq, dFD_dqd, D_inv);
//         nonLinearEffects(model, data, q, v);
//         C_bar = data.nle;

//         // compute drift related terms
//         FD_bot = data.ddq;
//         VecX FD(2 * model.nv);
//         FD << v, FD_bot;

//         // compute G related terms
//         MatX DTD = D.transpose() * D;
//         MatX DinvTDinv = D_inv.transpose() * D_inv;
//         G.bottomRightCorner(model.nv, model.nv) = DTD;
//         G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;        

//         // compute L related terms
//         VecX drift = xd.row(i).transpose() - FD;
        
//         // compute barriers
//         double barrier_value = 1;
//         VecX d_barrier_dx = VecX::Zero(2 * model.nv);
//         for (size_t bid = 0; bid < barriers_vec.size(); bid++) {
//             barrier_value += barriers_vec[bid]->compute_value(x.row(i));
//         }

//         // Compute L
//         L_barr[i] = barrier_value * ( drift.transpose() * G * drift );
//     }
// }

void AghfPybindWrapper::update_NMT_aug(const Eigen::Ref<MatX> x, 
                        const Eigen::Ref<MatX> xd, 
                        const Eigen::Ref<MatX> xdd, 
                        const int num_samples,
                        Eigen::Ref<MatX> NMT)
{
    // Corresponds to the formulation where the lagrangian is augmented by summing
    // a term that corresponds to the barrier function.
    if (x.rows() != num_samples || x.cols() != 2*model.nv) {
        throw std::invalid_argument("x has wrong dimensions!");
    }
    if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
        throw std::invalid_argument("xd has wrong dimensions!");
    }
    if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
        throw std::invalid_argument("xdd has wrong dimensions!");
    }
    if (NMT.rows() != num_samples || NMT.cols() != 2*model.nv) {
        throw std::invalid_argument("NMT has wrong dimensions!");
    }

    // auto start = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_samples; i++) {   
        // get x information at each sample
        q = x.row(i).head(model.nv);
        v = x.row(i).tail(model.nv);
        xdp1 = xd.row(i).head(model.nv);
        xdp2 = xd.row(i).tail(model.nv);
        xddp1 = xdd.row(i).head(model.nv);
        xddp2 = xdd.row(i).tail(model.nv);
        
        // compute inertia matrix related terms (D and D_dot)
        update_D_D_dot(q, xdp1);

        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        pino::computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);
        nonLinearEffects(model, data, q, v);
        C_bar = data.nle;

        // compute drift related terms
        FD_bot = data.ddq;
        VecX FD(2 * model.nv);
        FD << v, FD_bot;
        
        // compute derivatives of generalized forces related terms
        pino::computeRNEADerivatives(model, data, q, v, zero_vec, 
                                     dCbar_dq, dCbar_dv, rnea_partial_da); 
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;
        
        // compute G related terms
        MatX DTD = D.transpose() * D;
        MatX DinvTDinv = D_inv.transpose() * D_inv;
        G.bottomRightCorner(model.nv, model.nv) = DTD;
        G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;

        // compute p
        VecX p2_top = -k_inv_diag * dFD_dq.transpose() * D * C_bar;
        VecX p3_top = p2_top;
        VecX p4_top = -2 * k_inv_diag * dFD_dq.transpose() * DTD * xdp2;

        VecX p2_bot = -DinvTDinv * dFD_dqd.transpose() * D * C_bar;
        VecX p3_bot = p2_bot;
        VecX p4_bot = -2 * DinvTDinv * dFD_dqd.transpose() * DTD * xdp2;

        // compute dg
        model.gravity.setZero(); // temporarily set gravity to zero
        pino::computeRNEADerivatives(model, data, q, zero_vec, xdp2 - FD_bot, 
                                     rnea_partial_dq, rnea_partial_dv, rnea_partial_da);
        // rnea_partial_dq now stores d D*(xdp2 - FD_bot) dq
        VecX dg_top = 2 * rnea_partial_dq.transpose() * (D * (xdp2 - FD_bot));
        model.gravity.linear()(2) = -9.81; // set the gravity back to normal

        // compute MT
        VecX M_top = VecX::Zero(model.nv);
        VecX M_bot = k * 2 * DinvTDinv * (xdp1 - v);
        VecX T_top = -k_inv_diag * dg_top;
        VecX T_bot = VecX::Zero(model.nv);

        // compute L related terms
        VecX drift = xd.row(i).transpose() - FD;

        double L = drift.transpose() * G * drift;

        G_inv_dL_dx.head(model.nv) = (p2_top + p3_top + p4_top) - M_top - T_top;
        G_inv_dL_dx.tail(model.nv) = (p2_bot + p3_bot + p4_bot) - M_bot - T_bot;

        G_inv_dL_dxd = 2 * drift;

        G_inv_d_dt_dL_dxd.head(model.nv) = 2 * (xddp1 - xdp2);
        G_inv_d_dt_dL_dxd.tail(model.nv) = 2 * DinvTDinv *
                                           (D_dot * D * xdp2 + 
                                            D_dot * C_bar + 
                                            D.transpose() * D_dot * xdp2 + 
                                            DTD * xddp2 + 
                                            D.transpose() * Cbar_dot);

        // compute barriers
        // double barrier_value = 1;
        VecX d_barrier_dx = VecX::Zero(2 * model.nv);
        for (size_t bid = 0; bid < activated_barriers_vec.size(); bid++) {
            d_barrier_dx += activated_barriers_vec[bid]->compute_derivative(x.row(i));
            // // std::cout << "bid: " << bid << " value: " << d_barrier_dx.transpose() << std::endl;
            // // std::cout << std::fixed << std::setprecision(20) <<  d_barrier_dx.transpose() << std::endl;
        }
        // double d_barrier_dt = xd.row(i) * d_barrier_dx;

        // // std::cout << "\tbarrier_value: " << barrier_value << std::endl;
        // // std::cout << "\td_barrier_dx: " << d_barrier_dx.transpose() << std::endl;
        // // std::cout << "\td_barrier_dt: " << d_barrier_dt << std::endl;
        // // std::cout << std::endl;

        // compute NMT
        // G_inv_dLprime_dx = G_inv * d_barrier_dx * L + barrier_value * G_inv_dL_dx;
        // G_inv_d_dt_dLprime_dxd = d_barrier_dt * G_inv_dL_dxd + barrier_value * G_inv_d_dt_dL_dxd;
        NMT.row(i) = G_inv_d_dt_dL_dxd - G_inv_dL_dx - G_inv * d_barrier_dx;

        // Print the 3 components that make up NMT
        // // std::cout << "NMT.row(i): " << NMT.row(i) << std::endl;
        // // std::cout << "G_inv_d_dt_dL_dxd: " << G_inv_d_dt_dL_dxd.transpose() << std::endl;
        // // std::cout << "G_inv_dL_dx: " << G_inv_dL_dx.transpose() << std::endl;
        // // std::cout << "d_barrier_dx: " << d_barrier_dx.transpose() << std::endl;
        // // std::cout << std::endl;

        // // std::cout << "\tL: " << L << std::endl;
        // // std::cout << "\tG_inv_dL_dx:" <<  G_inv_dL_dx.transpose() << std::endl;
        // // std::cout << "\tG_inv_dL_dxd:" <<  G_inv_dL_dxd.transpose() << std::endl;
        // // std::cout << "\tG_inv_d_dt_dL_dxd:" <<  G_inv_d_dt_dL_dxd.transpose() << std::endl;
        // // std::cout << "\tG_inv_dLprime_dx:" <<  G_inv_dLprime_dx.transpose() << std::endl;
        // // std::cout << "\tG_inv_d_dt_dLprime_dxd:" <<  G_inv_d_dt_dLprime_dxd.transpose() << std::endl;
        // // std::cout << std::endl;
    }

    // auto stop = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    // // std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";    
}

void AghfPybindWrapper::update_NMT(const Eigen::Ref<MatX> x, 
                                   const Eigen::Ref<MatX> xd, 
                                   const Eigen::Ref<MatX> xdd, 
                                   const int num_samples,
                                   Eigen::Ref<MatX> NMT)
{
    // Corresponds to the formulation where the lagrangian is augmented by multiplying it
    // by a barrier function
    if (x.rows() != num_samples || x.cols() != 2*model.nv) {
        throw std::invalid_argument("x has wrong dimensions!");
    }
    if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
        throw std::invalid_argument("xd has wrong dimensions!");
    }
    if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
        throw std::invalid_argument("xdd has wrong dimensions!");
    }
    if (NMT.rows() != num_samples || NMT.cols() != 2*model.nv) {
        throw std::invalid_argument("NMT has wrong dimensions!");
    }

    // auto start = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_samples; i++) {   
        // get x information at each sample
        q = x.row(i).head(model.nv);
        v = x.row(i).tail(model.nv);
        xdp1 = xd.row(i).head(model.nv);
        xdp2 = xd.row(i).tail(model.nv);
        xddp1 = xdd.row(i).head(model.nv);
        xddp2 = xdd.row(i).tail(model.nv);
        
        // compute inertia matrix related terms (D and D_dot)
        update_D_D_dot(q, xdp1);

        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        pino::computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);
        nonLinearEffects(model, data, q, v);
        C_bar = data.nle;

        // compute drift related terms
        FD_bot = data.ddq;
        VecX FD(2 * model.nv);
        FD << v, FD_bot;
        
        // compute derivatives of generalized forces related terms
        pino::computeRNEADerivatives(model, data, q, v, zero_vec, 
                                     dCbar_dq, dCbar_dv, rnea_partial_da); 
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;
        
        // compute G related terms
        MatX DTD = D.transpose() * D;
        MatX DinvTDinv = D_inv.transpose() * D_inv;
        G.bottomRightCorner(model.nv, model.nv) = DTD;
        G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;

        // compute p
        VecX p2_top = -k_inv_diag * dFD_dq.transpose() * D * C_bar;
        VecX p3_top = p2_top;
        VecX p4_top = -2 * k_inv_diag * dFD_dq.transpose() * DTD * xdp2;

        VecX p2_bot = -DinvTDinv * dFD_dqd.transpose() * D * C_bar;
        VecX p3_bot = p2_bot;
        VecX p4_bot = -2 * DinvTDinv * dFD_dqd.transpose() * DTD * xdp2;

        // compute dg
        model.gravity.setZero(); // temporarily set gravity to zero
        pino::computeRNEADerivatives(model, data, q, zero_vec, xdp2 - FD_bot, 
                                     rnea_partial_dq, rnea_partial_dv, rnea_partial_da);
        // rnea_partial_dq now stores d D*(xdp2 - FD_bot) dq
        VecX dg_top = 2 * rnea_partial_dq.transpose() * (D * (xdp2 - FD_bot));
        model.gravity.linear()(2) = -9.81; // set the gravity back to normal

        // compute MT
        VecX M_top = VecX::Zero(model.nv);
        VecX M_bot = k * 2 * DinvTDinv * (xdp1 - v);
        VecX T_top = -k_inv_diag * dg_top;
        VecX T_bot = VecX::Zero(model.nv);

        // compute L related terms
        VecX drift = xd.row(i).transpose() - FD;

        double L = drift.transpose() * G * drift;

        G_inv_dL_dx.head(model.nv) = (p2_top + p3_top + p4_top) - M_top - T_top;
        G_inv_dL_dx.tail(model.nv) = (p2_bot + p3_bot + p4_bot) - M_bot - T_bot;

        G_inv_dL_dxd = 2 * drift;

        G_inv_d_dt_dL_dxd.head(model.nv) = 2 * (xddp1 - xdp2);
        G_inv_d_dt_dL_dxd.tail(model.nv) = 2 * DinvTDinv *
                                           (D_dot * D * xdp2 + 
                                            D_dot * C_bar + 
                                            D.transpose() * D_dot * xdp2 + 
                                            DTD * xddp2 + 
                                            D.transpose() * Cbar_dot);

        // compute barriers
        double barrier_value = 1;
        VecX d_barrier_dx = VecX::Zero(2 * model.nv);
        for (size_t bid = 0; bid < barriers_vec.size(); bid++) {
            barrier_value += barriers_vec[bid]->compute_value(x.row(i));
            d_barrier_dx += barriers_vec[bid]->compute_derivative(x.row(i));
        }
        double d_barrier_dt = xd.row(i) * d_barrier_dx;

        // // std::cout << "\tbarrier_value: " << barrier_value << std::endl;
        // // std::cout << "\td_barrier_dx: " << d_barrier_dx.transpose() << std::endl;
        // // std::cout << "\td_barrier_dt: " << d_barrier_dt << std::endl;
        // // std::cout << std::endl;

        // compute NMT
        G_inv_dLprime_dx = G_inv * d_barrier_dx * L + barrier_value * G_inv_dL_dx;
        G_inv_d_dt_dLprime_dxd = d_barrier_dt * G_inv_dL_dxd + barrier_value * G_inv_d_dt_dL_dxd;
        NMT.row(i) = G_inv_d_dt_dLprime_dxd - G_inv_dLprime_dx;

        // // std::cout << "\tL: " << L << std::endl;
        // // std::cout << "\tG_inv_dL_dx:" <<  G_inv_dL_dx.transpose() << std::endl;
        // // std::cout << "\tG_inv_dL_dxd:" <<  G_inv_dL_dxd.transpose() << std::endl;
        // // std::cout << "\tG_inv_d_dt_dL_dxd:" <<  G_inv_d_dt_dL_dxd.transpose() << std::endl;
        // // std::cout << "\tG_inv_dLprime_dx:" <<  G_inv_dLprime_dx.transpose() << std::endl;
        // // std::cout << "\tG_inv_d_dt_dLprime_dxd:" <<  G_inv_d_dt_dLprime_dxd.transpose() << std::endl;
        // // std::cout << std::endl;
    }

    // auto stop = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    // // std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";
}


void AghfPybindWrapper::get_NMT_jac(const Eigen::Ref<MatX> x, 
                                   const Eigen::Ref<MatX> xd, 
                                   const Eigen::Ref<MatX> xdd, 
                                   const int num_samples,
                                   Eigen::Ref<MatX> NMT_jac)
{
    // Corresponds to the formulation where the lagrangian is augmented by multiplying it
    // by a barrier function

    // std::cout << "inside jacobian function" << std::endl;
    if (x.rows() != num_samples || x.cols() != 2*model.nv) {
        throw std::invalid_argument("x has wrong dimensions!");
    }
    // std::cout << "past first check" << std::endl;
    if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
        throw std::invalid_argument("xd has wrong dimensions!");
    }
    // std::cout << "past 2nd check" << std::endl;
    if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
        throw std::invalid_argument("xdd has wrong dimensions!");
    }
    // std::cout << "past 3rd check" << std::endl;
    if (NMT_jac.rows() != 2*model.nv*num_ps_nodes || NMT_jac.cols() != 2*model.nv*num_ps_nodes) {
        throw std::invalid_argument("NMT jac has wrong dimensions!");
    }

    // std::cout << "x(" << x.rows() << ", " << x.cols() << ")" << std::endl;
    // std::cout << "xd(" << xd.rows() << ", " << xd.cols() << ")" << std::endl;
    // std::cout << "xdd(" << xdd.rows() << ", " << xdd.cols() << ")" << std::endl;

    // auto start = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_samples; i++) {  
        // std::cout << "in for loop" << std::endl; 
        // std::cout << "Just entered the loop" << std::endl;
        // get x information at each sample
        q = x.row(i).head(model.nv);
        v = x.row(i).tail(model.nv);
        xdp1 = xd.row(i).head(model.nv);
        xdp2 = xd.row(i).tail(model.nv);
        xddp1 = xdd.row(i).head(model.nv);
        xddp2 = xdd.row(i).tail(model.nv);

        
        // std::cout << "About to run get_D_partials" << std::endl;
        // compute inertia matrix related terms (D, dD_dq, ddD_ddq and D_dot)
        // print the number of rows  of all the inputs to the function get_D_partials
        // std::cout << "q.rows(): " << q.rows() << std::endl;
        // std::cout << "xdp1.rows(): " << xdp1.rows() << std::endl;

        // print number of rows and columns in a single line  of D, D_dot
        // std::cout << "D.rows(): " << D.rows() << " D.cols(): " << D.cols() << std::endl;
        // std::cout << "D_dot.rows(): " << D_dot.rows() << " D_dot.cols(): " << D_dot.cols() << std::endl;
        

        get_D_partials(q, xdp1, D, D_dot, dD_dq, ddD_ddq);

        // std::cout << "About to run computeABADerivatives" << std::endl;
        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        pino::computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);

        //Compute C_bar
        nonLinearEffects(model, data, q, v);
        C_bar = data.nle;

        FD_bot = data.ddq;

        // compute derivatives of grouped Coriolis-Gravity Terms
        pino::computeRNEADerivatives(model, data, q, v, zero_vec, 
                                     dCbar_dq, dCbar_dv, rnea_partial_da); 
        Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;


        // Use RNEA2D to compute double derivatives of grouped Coriolis-Gravity Term
        // std::cout << "About to run ComputeRNEASecondOrderDerivatives for Coriolis Derivs" << std::endl;
        pino::ComputeRNEASecondOrderDerivatives(model, data, q, v, zero_vec,
                                             ddC_ddq, ddC_ddv, ddC_dqdv, dtau_dadq);

        Eigen::array<int, 3> shuffle_dims = {0, 2, 1}; // Define the permuation dimensions
        ddC_dvdq = ddC_dqdv.shuffle(shuffle_dims);

        //Compute dDinv_dq
        // std::cout << "About to Compute dDinv_dq" << std::endl;
        Eigen::TensorMap<Eigen::Tensor<double, 2>> Dinv_tensor(D_inv.data(), model.nv, model.nv);
        Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {Eigen::IndexPair<int>(1, 0)}; // Define the contraction mapping.
        Eigen::Tensor<double, 3> dDinv_dq_perm = -Dinv_tensor.contract(dD_dq.contract(Dinv_tensor, contract_dims), contract_dims); //do batched matrix multiplication
        dDinv_dq = dDinv_dq_perm.shuffle(shuffle_dims); // permute dimesnions to get the tensor arranged in the right order

        // Compute double derivatives of Forward dynamics 
        // std::cout << "About to run ComputeRNEASecondOrderDerivatives for ID Derivs" << std::endl;
        // Use RNEA2D to compute double derivatives of ID
        pino::ComputeRNEASecondOrderDerivatives(model, data, q, v, FD_bot,              //Need to use FD_bot because you need the acceleration that corresponds 
                                             ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq); // to FD with tau = 0, in order to get the corresponding ID s.t. ID(FD) 
                                                                                    

        for (int idx = 0; idx < model.nv; idx++){
            // std::cout << "dD_dq(:,:," << idx << ")" << std::endl;
            // std::cout << std::fixed << std::setprecision(4);
            // std::cout << dD_dq.chip<2>(idx) << std::endl;
        }

        for (int idx = 0; idx < model.nv; idx++){
            // std::cout << "dDinv_dq(:,:," << idx << ")" << std::endl;
            // std::cout << std::fixed << std::setprecision(4);
            // std::cout << dDinv_dq.chip<2>(idx) << std::endl;
        }

        // std::cout << "About to run Shubham code for FD Derivs" << std::endl;
        // ABA_double_derivs(dFD_dq_T, dFD_dqd_T, D_inv, ddID_ddq, ddID_ddv, ddID_dqdv, ddID_dadq, 
        //                                             ddFD_ddq, ddFD_ddv, ddFD_dqdv, ddFD_dtaudq);

        ABA_double_derivs(dFD_dq, dFD_dqd, D_inv, ddID_ddq, ddID_ddv, ddID_dqdv, dD_dq, 
                                                    ddFD_ddq, ddFD_ddv, ddFD_dqdv, ddFD_dtaudq);
        ddFD_dvdq = ddFD_dqdv.shuffle(shuffle_dims);
        // std::cout << "Done running Shubham code for FD Derivs" << std::endl;


        // std::cout << "About to run get_DTD_terms" << std::endl;
        get_DTD_terms(D, D_inv, dDinv_dq, DTD, DinvTDinv, DinvTDinv_dxp1); 
        // std::cout << "After get_DTD_terms" << std::endl;

        G.bottomRightCorner(model.nv, model.nv) = DTD;
        G_inv.bottomRightCorner(model.nv, model.nv) = DinvTDinv;

        // Get the d_NMT_a_terms
        gamma =  D_dot * (D * xdp2 + C_bar) + 
                 D * (D_dot * xdp2 + D * xddp2 + Cbar_dot);

        // std::cout << "after compute gamma" << std::endl;

        //initialize temporary objects for subsequent use
        Eigen::Tensor<double, 2> ddD_ddq_slice1(model.nv, model.nv);
        Eigen::Tensor<double, 2> ddD_ddq_slice2(model.nv, model.nv);

        //convert xdp1 to a 1D tensor for contraction
        Eigen::TensorMap<Eigen::Tensor<double, 1>> xdp1_tensor(xdp1.data(), model.nv);

        xdp2_p_FD = xdp2 - FD_bot;
        Eigen::TensorMap<Eigen::Tensor<double, 1>> xdp2_p_FD_tensor(xdp2_p_FD.data(), model.nv);
        
        // std::cout << "Compute dDdot_dq" << std::endl;
        //Compute dDdot_dq
        for (int u = 0; u < model.nv; u++) {
            for (int w = 0; w < model.nv; w++) {
                //For D_dot computation
                ddD_ddq_slice1 = ddD_ddq.chip<3>(u).chip<1>(w);
                dDdot_dq.chip<2>(u).chip<1>(w) = ddD_ddq_slice1.contract(xdp1_tensor,contract_dims);

                // For ddD_ddxp1_xdp2_p_FD computation
                ddD_ddq_slice2 = ddD_ddq.chip<3>(w).chip<2>(u);
                ddD_ddxp1_xdp2_p_FD.chip<2>(w).chip<1>(u) = ddD_ddq_slice2.contract(xdp2_p_FD_tensor,contract_dims);
            }
        }
        // std::cout << "After Compute dDdot_dq" << std::endl;

        D_xdp2_p_C = D * xdp2 + C_bar;
        // std::cout << "f1" << std::endl;
        Ddot_xdp2_p_D_xddp2_p_Cdot = D_dot*xdp2 + D*xddp2 + Cbar_dot;
        // std::cout << "f2" << std::endl;
        dD_dxp1_m_xdp2 = TensorVectorMult_3Dwith1D(xdp2, dD_dq, 1);

        // std::cout << "a" << std::endl;

        //compute dgamma_dxp1
        dgamma_dxp1 = TensorVectorMult_3Dwith1D(D_xdp2_p_C, dDdot_dq, 1) + 
                      D_dot * (dD_dxp1_m_xdp2 + dCbar_dq) + //dgamma_a_dxp1 (all terms till this line)
                      TensorVectorMult_3Dwith1D(Ddot_xdp2_p_D_xddp2_p_Cdot, dD_dq, 1) + 
                      D * (TensorVectorMult_3Dwith1D(xdp2, dDdot_dq, 1) + 
                          TensorVectorMult_3Dwith1D(xddp2, dD_dq, 1) +
                          TensorVectorMult_3Dwith1D(xdp1, ddC_ddq, 1) +
                          TensorVectorMult_3Dwith1D(xdp2, ddC_dvdq, 1)); //dgamma_b_dxp1 (all terms till this line)

        // std::cout << "1" <<  std::endl;

        // Compute the partials of NMT_a
        dNMT_a_dxp1.block(model.nv, 0, model.nv, model.nv) = 2 * (TensorVectorMult_3Dwith1D(gamma, DinvTDinv_dxp1, 1) + DinvTDinv * dgamma_dxp1);

        dNMT_a_dxp2.block(model.nv, 0, model.nv, model.nv) = 2 * DinvTDinv * (D_dot * dCbar_dv +
                                                                              D * (TensorVectorMult_3Dwith1D(xdp1, ddC_dqdv, 1) +
                                                                                  TensorVectorMult_3Dwith1D(xdp2, ddC_ddv, 1)));

        twoC_p_2D_xdp2 = 2 * (C_bar + D * xdp2);
        D_2C_p_2D_xdp2 = D * twoC_p_2D_xdp2;

        /* Compute alpha terms*/
        neg_dFD_dq_T = -dFD_dq.transpose();
        neg_dFD_dv_T = -dFD_dqd.transpose();


        alpha1 = neg_dFD_dq_T * D_2C_p_2D_xdp2;
        alpha2 = neg_dFD_dv_T * D_2C_p_2D_xdp2;

        // std::cout << "2" << std::endl;

        // Negate and transpose FD double derivatives for ease of subsequent multiplication
        Eigen::array<int, 3> tensor_transpose_dims = {1, 0, 2}; // Define the tensor tranpose dimensions
        neg_ddFD_ddq_T = -ddFD_ddq.shuffle(tensor_transpose_dims);
        neg_ddFD_dqdv_T = -ddFD_dqdv.shuffle(tensor_transpose_dims);
        neg_ddFD_ddv_T = -ddFD_ddv.shuffle(tensor_transpose_dims);
        neg_ddFD_dvdq_T = -ddFD_dvdq.shuffle(tensor_transpose_dims);

        neg_dFD_dq = -dFD_dq;
        neg_dFD_dv = -dFD_dqd;

        dalpha_b_block = TensorVectorMult_3Dwith1D(twoC_p_2D_xdp2, dD_dq, 1) +
                         2 * D * (dCbar_dq + dD_dxp1_m_xdp2);


        MatX d_alpha1_xp1_a = TensorVectorMult_3Dwith1D(D_2C_p_2D_xdp2, neg_ddFD_ddq_T, 1);
        MatX d_alpha2_xp1_a = TensorVectorMult_3Dwith1D(D_2C_p_2D_xdp2, neg_ddFD_dvdq_T, 1);
        
        // std::cout << "3" << std::endl;

        d_alpha1_dxp1 = TensorVectorMult_3Dwith1D(D_2C_p_2D_xdp2, neg_ddFD_ddq_T, 1) +
                        neg_dFD_dq_T * dalpha_b_block;

        d_alpha2_dxp1 = TensorVectorMult_3Dwith1D(D_2C_p_2D_xdp2, neg_ddFD_dvdq_T, 1) +
                        neg_dFD_dv_T * dalpha_b_block;

        MatX dD_dxp1_2C_p_2D_xdp2 = TensorVectorMult_3Dwith1D(twoC_p_2D_xdp2, dD_dq, 1);
        MatX d_alpha1_xp1_b = neg_dFD_dq_T * dalpha_b_block;

        /* Compute GAMMA terms*/
        dD_dxp1_xp2_p_FD = TensorVectorMult_3Dwith1D(xdp2_p_FD, dD_dq, 1);
        D_xdp2_p_FD = D * xdp2_p_FD;

        GAMMA = 2 * k_inv_diag * dD_dxp1_xp2_p_FD.transpose() * D_xdp2_p_FD;

        Eigen::array<int, 3> GAMMA_shuffle_dims = {2, 0, 1}; // Define the permuation dimensions
        d_GAMMA_block_temp = TensorMatrixMult_3Dwith2D(neg_dFD_dq, dD_dq, 1, 0) + ddD_ddxp1_xdp2_p_FD;
        d_GAMMA_block = d_GAMMA_block_temp.shuffle(GAMMA_shuffle_dims);

        dGAMMA_dxp1 = 2 * k_inv_diag * (TensorVectorMult_3Dwith1D(D_xdp2_p_FD, d_GAMMA_block, 1) + //dGamma_dxp1_a
                                        dD_dxp1_xp2_p_FD.transpose() * (dD_dxp1_xp2_p_FD + D * neg_dFD_dq)); //dGamma_dxp1_b

        xdp1_m_xp2 = xdp1 - v;

        /* Compute dNMT_b_dxp1 */
        dNMT_b_dxp1.block(0, 0, model.nv, model.nv) = k_inv_diag * d_alpha1_dxp1 + // dNMT_b_dxp1_ana_alph term
                                                      dGAMMA_dxp1;                 // dNMT_b_dxp1_ana_GAMMA term
        
        dNMT_b_dxp1.block(model.nv, 0, model.nv, model.nv) = TensorVectorMult_3Dwith1D(alpha2, DinvTDinv_dxp1, 1) +
                                                             DinvTDinv * d_alpha2_dxp1 +                                            // dNMT_b_dxp1_ana_alph terms
                                                             - 2 * k * TensorVectorMult_3Dwith1D(xdp1_m_xp2, DinvTDinv_dxp1, 1);    // dNMT_b_dxp1_ana_M terms

        /* Compute dNMT_b_dxp2 */
        // std::cout << "4" << std::endl;

        // Compute dNMT_b_dxp2 alpha terms 
        two_D_dC_dxp2 = 2 * D * dCbar_dv;

        d_alpha1_dxp2 = TensorVectorMult_3Dwith1D(D_2C_p_2D_xdp2, neg_ddFD_dqdv_T, 1) +
                        neg_dFD_dq_T * two_D_dC_dxp2;

        d_alpha2_dxp2 = TensorVectorMult_3Dwith1D(D_2C_p_2D_xdp2, neg_ddFD_ddv_T, 1) +
                        neg_dFD_dv_T * two_D_dC_dxp2;

        // Compute dNMT_b_dxp2 GAMMA terms 
        dD_dxp1_dFD_xp2_temp = TensorMatrixMult_3Dwith2D(neg_dFD_dv, dD_dq, 1, 0);
        dD_dxp1_dFD_xp2 = dD_dxp1_dFD_xp2_temp.shuffle(GAMMA_shuffle_dims);

        // std::cout << "5" << std::endl;

        dNMT_b_dxp2.block(0, 0, model.nv, model.nv) = k_inv_diag * (d_alpha1_dxp2 +                                                  // dNMT_b_dxp2_ana_alph term
                                                                   2 * (TensorVectorMult_3Dwith1D(D_xdp2_p_FD, dD_dxp1_dFD_xp2, 1) + // dGAMMA_dxp2_a
                                                                        dD_dxp1_xp2_p_FD.transpose() * D * -dFD_dqd));                // dGAMMA_dxp2_b


        dNMT_b_dxp2.block(model.nv, 0, model.nv, model.nv) = DinvTDinv * (d_alpha2_dxp2 +
                                                             2 * k_diag);

        dNMT_dxp1 = dNMT_a_dxp1 - dNMT_b_dxp1;
        dNMT_dxp2 = dNMT_a_dxp2 - dNMT_b_dxp2;

        // std::cout << "6" << std::endl;

        /* Compute dNMT_dxdp1 */
        // Compute gamma terms
        dgamma_dxdp1 = TensorVectorMult_3Dwith1D(D_xdp2_p_C, dD_dq, 1) + //dD_dq_D_xdp2_p_C
                       D * (dD_dxp1_m_xdp2 + dCbar_dq);
        

        dNMT_dxdp1.block(model.nv, 0, model.nv, model.nv) = 2 * DinvTDinv * (dgamma_dxdp1 +
                                                                            k_diag);

        // std::cout << "7" << std::endl;

        /* Compute dNMT_dxdp2 */
        // Compute gamma terms
        dgamma_dxdp2 = D_dot * D + D * (D_dot + dCbar_dv);

        // Compute GAMMA terms
        dD_dxp1_I_temp = TensorMatrixMult_3Dwith2D(eye_modelnv, dD_dq, 1, 0);
        dD_dxp1_I = dD_dxp1_I_temp.shuffle(GAMMA_shuffle_dims);

        dNMT_dxdp2.block(0, 0, model.nv, model.nv) = -2 * eye_modelnv +                                                         //dNMT_dxdp2_gamma
                                                     -2 * k_inv_diag * (neg_dFD_dq_T * DTD +                                    //-dNMT_dxdp2_alpha
                                                                        TensorVectorMult_3Dwith1D(D_xdp2_p_FD, dD_dxp1_I, 1) +
                                                                        dD_dxp1_xp2_p_FD.transpose() * D);                      //-dNMT_dxdp2_GAMMA

        
        dNMT_dxdp2.block(model.nv, 0, model.nv, model.nv) = 2 * DinvTDinv * (dgamma_dxdp2 +         //dNMT_dxdp2_gamma
                                                                            -neg_dFD_dv_T * DTD);   //dNMT_dxdp2_alpha

        dNMT_dxddp1.block(0, 0, model.nv, model.nv) = 2*eye_modelnv;

        dNMT_dxddp2.block(model.nv, 0, model.nv, model.nv) = 2 * eye_modelnv;
        

        // std::cout << "About to start barrier stuff" << std::endl;

        // Compute dGinv_dx
        Eigen::array<Eigen::Index, 3> offsets = {model.nv, model.nv, 0};
        Eigen::array<Eigen::Index, 3> extents = {model.nv, model.nv, model.nv};
        dGinv_dx.slice(offsets, extents) = DinvTDinv_dxp1;

        // Reset everything back to 0   
        double barrier_val = 0;   
        d_barrier_dx.setZero();
        dd_barrier_ddx.setZero();

        /* Add block that will compute barrier to be added to the jacobian if there are any barriers*/
        // compute barriers
        // barrier_value = 1;
        // dd_barrier_ddx = MatX::Zero(2 * model.nv, 2 * model.nv);
        for (size_t bid = 0; bid < activated_barriers_vec.size(); bid++) {
            // std::cout << "x: " << x.row(i) << std::endl;
            double barrier_val_i = activated_barriers_vec[bid]->compute_value(x.row(i));
            barrier_deriv_and_hessian = activated_barriers_vec[bid]->compute_hessian(x.row(i));
            // std::cout << "Just go out of barrier " << std::endl;
            // std::cout << "barrier_deriv_and_hessian.first " << std::endl;
            // std::cout << barrier_deriv_and_hessian.first << std::endl;
            // std::cout << "d_barrier_dx " << std::endl;
            // std::cout << d_barrier_dx << std::endl;
            // std::cout << "barrier_deriv_and_hessian.second " << std::endl;
            // std::cout << barrier_deriv_and_hessian.second << std::endl;
            // std::cout << "dd_barrier_ddx " << std::endl;
            // std::cout << dd_barrier_ddx << std::endl;
            barrier_val += barrier_val_i;
            d_barrier_dx += barrier_deriv_and_hessian.first;
            dd_barrier_ddx += barrier_deriv_and_hessian.second;
            // // std::cout << "bid: " << bid << " value: " << d_barrier_dx.transpose() << std::endl;
            // // std::cout << std::fixed << std::setprecision(20) <<  d_barrier_dx.transpose() << std::endl;
        }


        /* Add block that will compute barrier to be added to the jacobian if there are any barriers*/

        /* Build full jacobian matrices*/
        dNMT_dx_temp << dNMT_dxp1, dNMT_dxp2;
        dNMT_dxd << dNMT_dxdp1, dNMT_dxdp2;
        dNMT_dxdd << dNMT_dxddp1, dNMT_dxddp2;


        // std::cout << "Done with NMT derivs cons " << std::endl;
        // std::cout << "dNMT_dx_temp" << std::endl;
        // std::cout << dNMT_dx_temp << std::endl;

        // std::cout << "About to start addition of barrier derivs to dNMT_dx " << std::endl;

        // for (int idx = 0; idx < 2*model.nv; idx++){
        //     std::cout << "dGinv_dx(:,:," << idx << ")" << std::endl;
        //     std::cout << dGinv_dx.chip<2>(idx) <<std::endl;
        // }

        // std::cout << "########################" << i << "##################################" << std::endl;
        
        // std::cout << "q:" << q << "v:" << v << std::endl; 

        // std::cout << "barrier_val" << std::endl;
        // std::cout << barrier_val << std::endl; 

        // std::cout << "d_barrier_dx" << std::endl;
        // std::cout << d_barrier_dx << std::endl; 

        // std::cout << "dG_inv_dxp1(:,:,i) * d_barrier_dx" << std::endl;
        // std::cout << TensorVectorMult_3Dwith1D(d_barrier_dx, dGinv_dx, 1) << std::endl; 

        // std::cout << "dd_barrier_ddx" << std::endl;
        // std::cout << dd_barrier_ddx << std::endl;   

        // std::cout << "-G_inv * dd_barrier_ddx" << std::endl;
        // std::cout << -G_inv * dd_barrier_ddx << std::endl;    
        

        //Need last chain rule term. Do multiplication tensor with dGinv_dx        
        dNMT_dx = dNMT_dx_temp - G_inv * dd_barrier_ddx - TensorVectorMult_3Dwith1D(d_barrier_dx, dGinv_dx, 1);

        // std::cout << "dNMT_dx" << std::endl;
        // std::cout << dNMT_dx << std::endl; 

        // std::cout << "Finished Adding barrier derivs to dNMT_dx" << std::endl;

        // Build large matrices that have the jacobian at each of the ps nodes for better vectorized computation
        for (int nmt_idx = 0; nmt_idx < 2*model.nv; nmt_idx++){
            int jac_idx = nmt_idx * num_ps_nodes + i;
            
            // std::cout << "nmt_idx" << std::endl;
            // std::cout << nmt_idx << std::endl;

            // std::cout << "jac_idx" << std::endl;
            // std::cout << jac_idx << std::endl;dNMT_dx
            // if (jac_idx == 35) {
            //     std::cout << "##########################################################" << std::endl;
            //     std::cout << "THIS IS THE JACOBIAN TERM WITH THE ERROR" << std::endl;
            //     std::cout << "dNMT_dx_temp" << std::endl;
            //     std::cout << dNMT_dx_temp << std::endl; 
            //     std::cout << "dNMT_dx" << std::endl;
            //     std::cout << dNMT_dx << std::endl;
            //     std::cout << "-G_inv * dd_barrier_ddx" << std::endl;
            //     std::cout << -G_inv * dd_barrier_ddx << std::endl;
            //     std::cout << "-dG_inv_dxp1(:,:,i) * db_dx_ana" << std::endl;
            //     std::cout << -TensorVectorMult_3Dwith1D(d_barrier_dx, dGinv_dx, 1) << std::endl;
            //     std::cout << "Erroneous row" << std::endl;
            //     std::cout << Eigen::kroneckerProduct(dNMT_dx.row(nmt_idx), kron_ones) << std::endl;

            // }
            NMT_jac_x.row(jac_idx) = Eigen::kroneckerProduct(dNMT_dx.row(nmt_idx), kron_ones);
            NMT_jac_xd.row(jac_idx) = Eigen::kroneckerProduct(dNMT_dxd.row(nmt_idx), kron_ones);
            NMT_jac_xdd.row(jac_idx) = Eigen::kroneckerProduct(dNMT_dxdd.row(nmt_idx), kron_ones);
        }

    }

    // std::cout << " just before the end: "<< std::endl;
    // printe the dimensions(row, colummn) of NMT_jac_x
    // std::cout << "NMT_jac_x: " << NMT_jac_x.rows() << " " << NMT_jac_x.cols() << std::endl;
    // std::cout << "NMT_jac_xd: " << NMT_jac_xd.rows() << " " << NMT_jac_xd.cols() << std::endl;
    // std::cout << "NMT_jac_xdd: " << NMT_jac_xdd.rows() << " " << NMT_jac_xdd.cols() << std::endl;
    // print the dimensions of jac_aps, jac_daps, jac_ddaps
    // std::cout << "jac_aps: " << jac_aps.rows() << " " << jac_aps.cols() << std::endl;
    // std::cout << "jac_daps: " << jac_daps.rows() << " " << jac_daps.cols() << std::endl;
    // std::cout << "jac_ddaps: " << jac_ddaps.rows() << " " << jac_ddaps.cols() << std::endl;


    // Compute the full jacobian using chain rule to account for mixing ps terms
    NMT_jac = NMT_jac_x.array() * jac_aps.array() +
                   NMT_jac_xd.array() * jac_daps.array() +
                   NMT_jac_xdd.array() * jac_ddaps.array();


    // auto stop = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);

    // std::cout << std::fixed << std::setprecision(4);
    // std::cout << "NMT_jac_x: "<< std::endl;
    // std::cout << NMT_jac_x << std::endl;

    // std::cout << "Elapsed time: " << duration.count() << " us with " << num_samples << " samples\n";
}

void AghfPybindWrapper::update_NMT_doubleint(const Eigen::Ref<MatX> x, 
                                             const Eigen::Ref<MatX> xd, 
                                             const Eigen::Ref<MatX> xdd, 
                                             const int num_samples,
                                             Eigen::Ref<MatX> NMT)
{
    // if (x.rows() != num_samples || x.cols() != 2*model.nv) {
    //     throw std::invalid_argument("x has wrong dimensions!");
    // }
    // if (xd.rows() != num_samples || xd.cols() != 2*model.nv) {
    //     throw std::invalid_argument("xd has wrong dimensions!");
    // }
    // if (xdd.rows() != num_samples || xdd.cols() != 2*model.nv) {
    //     throw std::invalid_argument("xdd has wrong dimensions!");
    // }
    // if (NMT.rows() != num_samples || NMT.cols() != 2*model.nv) {
    //     throw std::invalid_argument("NMT has wrong dimensions!");
    // }

    // auto start = std::chrono::high_resolution_clock::now();
    int N = x.cols() / 2;
    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(N);
    v = VecX::Zero(N);
    xdp1 = VecX::Zero(N);
    xdp2 = VecX::Zero(N);
    xddp1 = VecX::Zero(N);
    xddp2 = VecX::Zero(N);
    
    VecX NMT_i = VecX::Zero(2 * N);
    for (size_t i = 0; i < num_samples; i++) {
        // get x information at each sample
        q = x.row(i).head(N);
        v = x.row(i).tail(N);
        xdp1 = xd.row(i).head(N);
        xdp2 = xd.row(i).tail(N);
        xddp1 = xdd.row(i).head(N);
        xddp2 = xdd.row(i).tail(N);
        
        // compute NMT
        NMT_i << xdp2 * (-2.0) + xddp1 * 2.0, 
                     xddp2 * 2.0 - k * (v - xdp1) * 2.0;
        NMT.row(i) = NMT_i;
    }
}

void AghfPybindWrapper::update_NMT_doubleint_vel_cons(const Eigen::Ref<MatX> x,
                                                      const Eigen::Ref<MatX> xd,
                                                      const Eigen::Ref<MatX> xdd,
                                                      const int num_samples,
                                                      Eigen::Ref<MatX> NMT)
{
    int N = x.cols() / 2;
    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(N);
    v = VecX::Zero(N);
    xdp1 = VecX::Zero(N);
    xdp2 = VecX::Zero(N);
    xddp1 = VecX::Zero(N);
    xddp2 = VecX::Zero(N);
    
    VecX NMT_i = VecX::Zero(2 * N);
    for (size_t i = 0; i < num_samples; i++) {
        // print i value
        // std::cout << "i: " << i << std::endl;

        // get x information at each sample
        q = x.row(i).head(N);
        v = x.row(i).tail(N);
        xdp1 = xd.row(i).head(N);
        xdp2 = xd.row(i).tail(N);
        xddp1 = xdd.row(i).head(N);
        xddp2 = xdd.row(i).tail(N);

        //print read values
        // std::cout << "q: " << q.transpose() << std::endl;
        // std::cout << "v: " << v.transpose() << std::endl;
        // std::cout << "xdp1: " << xdp1.transpose() << std::endl;
        // std::cout << "xdp2: " << xdp2.transpose() << std::endl;
        // std::cout << "xddp1: " << xddp1.transpose() << std::endl;
        // std::cout << "xddp2: " << xddp2.transpose() << std::endl;


        // Calculate t2, t3, t4, and t5
        Eigen::VectorXd t2 = v.array() * 2.0;
        Eigen::VectorXd t3 = v.array() * 5.0e+1;
        Eigen::VectorXd t4 = t3.array() + 2.5e+2;
        Eigen::VectorXd t5 = t3.array() - 2.5e+2;

        // Calculate t6 and t7 using the hyperbolic tangent function (tanh)
        Eigen::VectorXd t6 = Eigen::tanh(t4.array());
        Eigen::VectorXd t7 = Eigen::tanh(t5.array());

        // Displaying the results
        // std::cout << "t2: " << t2.transpose() << std::endl;
        // std::cout << "t3: " << t3.transpose() << std::endl;
        // std::cout << "t4: " << t4.transpose() << std::endl;
        // std::cout << "t5: " << t5.transpose() << std::endl;
        // std::cout << "t6: " << t6.transpose() << std::endl;
        // std::cout << "t7: " << t7.transpose() << std::endl;


        VecX a = xddp2.array() * 2.0 -
                    k * (v - xdp1).array() * 2.0 -
                    k * (t6.array().pow(2) * 2.5e+1 - 2.5e+1) * (v.array() + 5.0).pow(2) +
                    k * (t7.array().pow(2) * 2.5e+1 - 2.5e+1) * (v.array() - 5.0).pow(2) +
                    k * (t6.array() / 2.0 - 1.0 / 2.0) * (t2.array() + 1.0e+1) -
                    k * (t7.array() / 2.0 + 1.0 / 2.0) * (t2.array() - 1.0e+1);

        // print a
        // std::cout << "a: " << a.transpose() << std::endl;

        // compute NMT
        NMT_i << xdp2 * (-2.0) + xddp1 * 2.0,
                 a;

        NMT.row(i) = NMT_i;
    }

}

void AghfPybindWrapper::update_NMT_spiral(const Eigen::Ref<MatX> x, 
                                          const Eigen::Ref<MatX> xd, 
                                          const Eigen::Ref<MatX> xdd, 
                                          const int num_samples,
                                          Eigen::Ref<MatX> NMT)
{
    int N = x.cols() / 2;
    // Allocate joint configuration as well as joint velocity and torque
    q = VecX::Zero(N);
    v = VecX::Zero(N);
    xdp1 = VecX::Zero(N);
    xdp2 = VecX::Zero(N);
    xddp1 = VecX::Zero(N);
    xddp2 = VecX::Zero(N);


    for (size_t i = 0; i < num_samples; i++) {
        q = x.row(i).head(N);
        v = x.row(i).tail(N);
        xdp1 = xd.row(i).head(N);
        xdp2 = xd.row(i).tail(N);
        xddp1 = xdd.row(i).head(N);
        xddp2 = xdd.row(i).tail(N);

        VecX t2 = xdp1 * 4.0;
        VecX t3 = xdp2 * 4.0;
        VecX t4 = x.row(i).head(N) * (1.4e+1 / 5.0);
        VecX t5 = x.row(i).tail(N) * (1.4e+1 / 5.0);
        VecX t6 = t3 - t5 - x.row(i).head(N) * (4.9e+1 / 5.0e+1) + xddp1 * 2.0 + (t3 + t5 - x.row(i).head(N) * 8.0) / k;
        VecX t7 = -t2 + t4 - x.row(i).tail(N) * (4.9e+1 / 5.0e+1) + xddp2 * 2.0 - k * (t2 + t4 + x.row(i).tail(N) * 8.0);

        // Concatenate t6 and t7 into a single row of NMT
        NMT.row(i) << t6.transpose(), t7.transpose();      
    }

}

void AghfPybindWrapper::get_NMT_barr_jac(const Eigen::Ref<MatX> x,
                                         const Eigen::Ref<MatX> xd,
                                         const Eigen::Ref<MatX> xdd,
                                         const int num_samples,
                                         Eigen::Tensor<double, 3> ddFK_ddx,
                                         std::vector< Eigen::Tensor<double, 3> > joints_ddFK_ddx)
{
    std::cout << "got inside the function" << std::endl;
    int jj = 0; // we are not looping over the samples
    // const VecX& q = x.head(model.nv);
    q = VecX::Zero(model.nv);
    q = x.row(jj).head(model.nv);

    std::cout << "q" << std::endl;
    std::cout << q << std::endl;

    pino::computeJointKinematicHessians(model, data, q);
    pino::updateFramePlacements(model, data);

    // pino::Data::Tensor3x kinematic_hessian(6, model.nv, model.nv);

    // std::cout << "model.nframes: " << model.nframes << std::endl;

    // kinematic_hessian.setZero();
    auto jointId = 3;
    // pino::getJointKinematicHessian(model, data, jointId, pino::LOCAL_WORLD_ALIGNED, kinematic_hessian);
    std::cout << "model.nframes: " << model.nframes << std::endl;
    std::cout << "model.joints.size(): " << model.joints.size() << std::endl;

    Eigen::Tensor<double, 3> kinematic_hessian2(6, model.nv, model.nv);
    kinematic_hessian2.setZero();

    pino::getJointKinematicHessian(model, data, jointId, pino::LOCAL_WORLD_ALIGNED, kinematic_hessian2);

    std::cout << "kinematic_hessian2 dimensions: " <<  kinematic_hessian2.dimensions() << std::endl;
    for (int idx = 0; idx < model.nv; idx++){
        std::cout << "kinematic_hessian2(:,:," << idx << ")" << std::endl;
        std::cout << kinematic_hessian2.chip<2>(idx) << std::endl;
    }

    std::cout << "ddFK_ddx dimensions: " <<  ddFK_ddx.dimensions() << std::endl;
    for (int idx = 0; idx < model.nv; idx++){
        std::cout << "ddFK_ddx(:,:," << idx << ")" << std::endl;
        std::cout << ddFK_ddx.chip<2>(idx) << std::endl;
    }

    for (int idx = 0; idx < model.nframes; idx++){
        auto frameId = idx;
        std::cout << "Adding frame: " << model.frames[frameId].name << " with ID: " << frameId << std::endl;
    }

    std::cout << "Done with this frame loop " << std::endl;

    // for (int ii = 0; ii < model.joints.size(); ii++) {
    //     // std::cout << "ii: " << ii << std::endl;
    //     auto jointId = ii;
    //     std::cout << "About to get Hessian for joint " << ii << std::endl;
    //     Eigen::Tensor<double, 3> kinematic_hessian = pino::getJointKinematicHessian(model, data, jointId, pino::LOCAL_WORLD_ALIGNED);
    //     std::cout << "Done with getting Hessian for joint " << ii << std::endl;

    //     joints_ddFK_ddx.push_back(kinematic_hessian);

    //     // Print the name of the frame
    //     std::cout << "Adding joint: " << model.names[jointId] << " with ID: " << jointId << std::endl;
    // }

}

#endif // PYBIND_WRAPPER_CPP