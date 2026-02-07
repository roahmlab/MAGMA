#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea-second-order-derivatives.hpp" 

#include "PybindWrapper.h"




#include <iostream>
#include <fstream>
#include <chrono>

// PINOCCHIO_MODEL_DIR is defined by the CMake but you can define your own directory here.
#ifndef PINOCCHIO_MODEL_DIR
    #define PINOCCHIO_MODEL_DIR "path_to_the_model_dir"
#endif

void copyPointerToEigenVector(Eigen::VectorXd& a, double* b, size_t n, size_t offset = 0) {
    for (size_t i = 0; i < n; i++) {
        a(i) = b[i + offset];
    }
}

void copyEigenVectorToPointer(double* a, Eigen::VectorXd& b, size_t n, size_t offset = 0) {
    for (size_t i = 0; i < n; i++) {
        a[i + offset] = b(i);
    }
}

void copyEigenMatrixToPointer(double* a, Eigen::MatrixXd& b, size_t m, size_t n, size_t offset = 0) {
    for (size_t i = 0; i < m; i++) {
        for (size_t j = 0; j < n; j++) {
            a[j * m + i + offset] = b(i,j);
        }
    }
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) {
    using namespace pinocchio;

    if (nrhs != 7) {
        std::cout << nrhs;
        mexErrMsgTxt("Expect 5 inputs: urdf_filename, q, qd,xdp1, u!\n");
    }
    
    const std::string urdf_filename = mxArrayToString(prhs[0]);

    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename, model);
    
    // // Build a data related to model
    Data data(model);

    // input the k_val
    if (!mxIsDouble(prhs[1]) || mxIsComplex(prhs[1]) || mxGetNumberOfElements(prhs[1]) != 1) {
    mexErrMsgTxt("The second input must be a non-complex scalar double.");
    }
    const double k_val = mxGetScalar(prhs[1]);
    
    // get the jtype value
    Eigen::VectorXd j_type_val = Eigen::VectorXd::Zero(model.nv);
    copyPointerToEigenVector(j_type_val, (double*)mxGetData(prhs[2]), model.nv, 0);

    // Instantiate AGHFPybind 
    AghfPybindWrapper aghfWrapper(urdf_filename, k_val, j_type_val);

    size_t num_samples = 0;
    size_t q_m = mxGetM(prhs[3]);
    size_t q_n = mxGetN(prhs[3]);
    size_t v_m = mxGetM(prhs[4]);
    size_t v_n = mxGetN(prhs[4]);
    size_t xdp1_m = mxGetM(prhs[5]);
    size_t xdp1_n = mxGetN(prhs[5]);
    size_t qdd_m = mxGetM(prhs[6]);
    size_t qdd_n = mxGetN(prhs[6]);

    if (q_m != model.nv || v_m != model.nv || qdd_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    if (q_n != v_n || q_n != qdd_n || v_n != qdd_n) {
        mexErrMsgTxt("Expect 3 matrix with same number of columns!\n");
    }    
    else {
        num_samples = q_n;
    }

    mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
    plhs[0] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[1] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[3] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
    plhs[4] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
    plhs[5] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        
    
    // Allocate joint configuration as well as joint velocity and torque
    Eigen::VectorXd q = randomConfiguration(model);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp1 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd acc = Eigen::VectorXd::Zero(model.nv);

    // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
    Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(model.nv);

    //Allocate vector for storing ddq for subsequent calculations
    Eigen::VectorXd ddq = Eigen::VectorXd::Zero(model.nv);

    // Allocate Matrices for D and D_dot: Mass matrix terms
    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd D_dot = Eigen::MatrixXd::Zero(model.nv, model.nv);

    // Allocate tensors for dD_dq and ddD_ddq
    Eigen::Tensor<double, 3> dD_dq(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 4> ddD_ddq(model.nv, model.nv, model.nv, model.nv);

    // Allocate result container
    Eigen::MatrixXd djoint_acc_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd djoint_acc_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd djoint_acc_dtau = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd dCbar_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::VectorXd Cbar_dot = Eigen::VectorXd::Zero(model.nv);
    Eigen::MatrixXd dCbar_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd rnea_partial_da = Eigen::MatrixXd::Zero(model.nv, model.nv);

    // Test double derivatives allocation
    // Eigen::Tensor<double, 3, Eigen::RowMajor> Tensor;
    Eigen::Tensor<double, 3> tensor(2, 2, 2);

    Eigen::Tensor<double, 3> dtau2_dq(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 3> dtau2_dv(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 3> dtau2_dqv(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 3> dtau_dadq(model.nv, model.nv, model.nv);

    // Assign values to the tensor. We'll simply fill it with numbers 1 to 8 for clarity.
    tensor.setValues({{{1.0, 5.0}, {3.0, 7.0}},  // First slice (z=1)
                      {{2.0, 6.0}, {4.0, 8.0}}}); // Second slice (z=2)

    for (size_t i = 0; i < num_samples; i++) {
        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(q, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
        copyPointerToEigenVector(v, (double*)mxGetData(prhs[4]), model.nv, i * model.nv);
        copyPointerToEigenVector(xdp1, (double*)mxGetData(prhs[5]), model.nv, i * model.nv);
        copyPointerToEigenVector(acc, (double*)mxGetData(prhs[6]), model.nv, i * model.nv);
        
        // Compute  d_Ddot/dxp1 test 1 (doesn't yield symmetric matrices)
        // model.gravity.setZero();
        // ComputeRNEASecondOrderDerivatives(model, data, q, zeros_, xdp1, dtau2_dq, dtau2_dv, dtau2_dqv, dtau_dadq);

        // Eigen::VectorXd indicator = Eigen::VectorXd::Zero(model.nv);
        // indicator(1) = 1;

        // get D and D_dot
        // aghfWrapper.update_D_D_dot(q, xdp1);
        
        std::cout << "about to dive in to custom featherstone function" << std::endl;
        // Test argument input version of update_D_D_dot
        aghfWrapper.get_D_partials(q,xdp1,D,D_dot,dD_dq,ddD_ddq);

        Eigen::TensorMap<Eigen::Tensor<double, 2>> D_tensor(D.data(), model.nv, model.nv);
        // Define the contraction mapping.
        Eigen::array<Eigen::IndexPair<int>, 1> contract_dims_AB = {Eigen::IndexPair<int>(1, 0)};
        
        // Perform the contraction (equivalent to the front slice of tensor A multiplied with tensor B for each slice).
        // Contraction works as follows tensorA (I,J,K) x tensorB (J,L)
        // tensorA.contract(tensorB, contract_dims_AB), with contract_dims_AB = (1,0)
        // This yields tensorAxB (I,K,L)
        // Eigen::Tensor<double, 3> dD_dq_m_D = dD_dq.contract(D_tensor, contract_dims_AB);
        Eigen::Tensor<double, 3> dD_dq_m_D = D_tensor.contract(dD_dq.contract(D_tensor, contract_dims_AB),contract_dims_AB);
        //(L,I) (I,J,K) x tensorB (J,L)
        std::cout << "dD_dq_m_D(:,:,1)" << std::endl;
        std::cout << dD_dq_m_D.chip<2>(0) <<std::endl;

        std::cout << "dD_dq_m_D(:,:,2)" << std::endl;
        std::cout << dD_dq_m_D.chip<2>(1) <<std::endl;

        Eigen::array<int, 3> shuffle_dims = {0, 2, 1};
        Eigen::Tensor<double, 3> dD_dq_m_D_permuted = dD_dq_m_D.shuffle(shuffle_dims);

        std::cout << "dD_dq_m_D_permuted(:,:,1)" << std::endl;
        std::cout << dD_dq_m_D_permuted.chip<2>(0) <<std::endl;

        std::cout << "dD_dq_m_D_permuted(:,:,2)" << std::endl;
        std::cout << dD_dq_m_D_permuted.chip<2>(1) <<std::endl;


        // // std::cout << "dD_dq" << std::endl;
        // // std::cout << dD_dq <<std::endl;
        // // 
        // // std::cout << "ddD_ddq" << std::endl;
        // // std::cout << ddD_ddq <<std::endl;
        // // 
        // // // Verify ability to compute all C partials
        // // ComputeRNEASecondOrderDerivatives(model, data, q, v, zeros_, dtau2_dq, dtau2_dv, dtau2_dqv, dtau_dadq);
        // // // computeRNEADerivatives(model, data, q, v, zeros_, djoint_acc_dq, djoint_acc_dv, djoint_acc_dtau);
        // // 
        // // std::cout << "ddC_ddq" << std::endl;
        // // std::cout << dtau2_dq <<std::endl;
        // // 
        // // std::cout << "dC_dqdv" << std::endl;
        // // std::cout << dtau2_dqv <<std::endl;
        // // 
        // // std::cout << "dC_ddv" << std::endl;
        // // std::cout << dtau2_dv <<std::endl;


        //Verify computation of dDdot_dq with pino (DOESNT WORK, TENSOR MULT ON WRONG DIMENSION)
        // model.gravity.setZero();
        // ComputeRNEASecondOrderDerivatives(model, data, q, zeros_, xdp1, dtau2_dq, dtau2_dv, dtau2_dqv, dtau_dadq);
        // // computeRNEADerivatives(model, data, q, v, zeros_, djoint_acc_dq, djoint_acc_dv, djoint_acc_dtau);
        // 
        // std::cout << "dDdot_dq" << std::endl;
        // std::cout << dtau2_dq <<std::endl;

        // std::cout << "dC_dq" << std::endl;
        // std::cout << djoint_acc_dq <<std::endl;


        // 
        // for (int i = 0; i < model.nv; ++i) {
        //     for (int j = 0; j < model.nv; ++j) {
        //         std::cout << djoint_acc_dq(i, j) << " ";
        //     }
        //     std::cout << "\n"; // End of row in slice.
        // }

        // for (int k = 0; k < model.nv; ++k) {
        //     std::cout << "Slice " << k << ":\n";
        //     for (int i = 0; i < model.nv; ++i) {
        //         for (int j = 0; j < model.nv; ++j) {
        //             std::cout << dtau2_dq(i, j, k) << " ";
        //         }
        //         std::cout << "\n"; // End of row in slice.
        //     }
        //     std::cout << "\n"; // End of slice.
        // }
        
        // Compute  d_Ddot/dxp1 test 1 
        // for (size_t j = 0; j < model.nv; j++) {
        //     Eigen::VectorXd indicator = Eigen::VectorXd::Zero(model.nv);
        //     indicator(j) = 1;
        //     ComputeRNEASecondOrderDerivatives(model, data, q, v, zeros_, dtau2_dq, dtau2_dv, dtau2_dqv, dtau_dadq);
        //     std::cout << "here" << std::endl;
        //     std::cout << dtau2_dq <<std::endl;
        //     std::cout << "indicator" << indicator << std::endl;
        //     // Hdot.col(j) = rnea_partial_dq * xdp1;
        // }

        // // Test D_dot
        // // Computes the inverse dynamics (RNEA) derivatives for all the joints of the robot
        // 
        // Eigen::MatrixXd Hdot = Eigen::MatrixXd::Zero(model.nv, model.nv);
        // for (size_t j = 0; j < model.nv; j++) {
        //     Eigen::VectorXd indicator = Eigen::VectorXd::Zero(model.nv);
        //     indicator(j) = 1;
        //     computeRNEADerivatives(model, data, q, zeros_, indicator, djoint_acc_dq, djoint_acc_dv, djoint_acc_dtau);
        //     std::cout << "here" << std::endl;
        //     std::cout << djoint_acc_dq <<std::endl;
        //     std::cout << "zeroVec" << zeros_ << std::endl;
        //     std::cout << "indicator" << indicator << std::endl;
        //     Hdot.col(j) = djoint_acc_dq * xdp1;
        // }
        // 
        // for (int i = 0; i < model.nv; ++i) {
        //     for (int j = 0; j < model.nv; ++j) {
        //         std::cout << Hdot(i, j) << " ";
        //     }
        //     std::cout << "\n"; // End of row in slice.
        // }

        // Copy result to output array

        copyEigenMatrixToPointer((double*)mxGetData(plhs[0]), D, model.nv, model.nv, i * model.nv * model.nv);
        copyEigenMatrixToPointer((double*)mxGetData(plhs[1]), D_dot, model.nv, model.nv, i * model.nv * model.nv);
        copyEigenMatrixToPointer((double*)mxGetData(plhs[2]), djoint_acc_dtau, model.nv, model.nv, i * model.nv * model.nv);
        copyEigenVectorToPointer((double*)mxGetData(plhs[3]), data.nle, model.nv, i * model.nv); // C_bar
        copyEigenVectorToPointer((double*)mxGetData(plhs[4]), Cbar_dot, model.nv, i * model.nv); // Cbar_dot
        copyEigenVectorToPointer((double*)mxGetData(plhs[5]), ddq, model.nv, i * model.nv);// ddq
            
    }
}