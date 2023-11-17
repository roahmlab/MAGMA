#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"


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
//     using namespace pinocchio;
// 
// //     if (nrhs != 4) {
// //         mexErrMsgTxt("Expect 4 inputs: urdf_filename, q, qd, u!\n");
// //     }
//     
//     const std::string urdf_filename = mxArrayToString(prhs[0]);
//     
//     // Load the URDF model
//     Model model;
//     pinocchio::urdf::buildModel(urdf_filename, model);
//     
//     // // Build a data related to model
//     Data data(model);
// 
//     size_t num_samples = 0;
//     size_t q_m = mxGetM(prhs[1]);
//     size_t q_n = mxGetN(prhs[1]);
//     size_t v_m = mxGetM(prhs[2]);
//     size_t v_n = mxGetN(prhs[2]);
//     size_t qdd_m = mxGetM(prhs[3]);
//     size_t qdd_n = mxGetN(prhs[3]);
// 
//     if (q_m != model.nv || v_m != model.nv || qdd_m != model.nv) {
//         mexPrintf("Expect matrix with %d rows!\n", model.nv);
//         mexErrMsgTxt("\n");
//     }
// 
//     if (q_n != v_n || q_n != qdd_n || v_n != qdd_n) {
//         mexErrMsgTxt("Expect 3 matrix with same number of columns!\n");
//     }    
//     else {
//         num_samples = q_n;
//     }
// 
//     plhs[0] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
// 
//     if (nlhs > 1) {
//         mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
//         plhs[1] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
//         plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
//         plhs[3] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
//         plhs[4] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
//         plhs[5] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
// //         plhs[6] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
//         plhs[6] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
//         
//     }
//     
//     // Allocate joint configuration as well as joint velocity and torque
//     Eigen::VectorXd q = randomConfiguration(model);
//     Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
//     Eigen::VectorXd acc = Eigen::VectorXd::Zero(model.nv);
// 
//     // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
//     Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(model.nv);
// 
//     // Allocate result container
//     Eigen::MatrixXd djoint_acc_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
//     Eigen::MatrixXd djoint_acc_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
//     Eigen::MatrixXd djoint_acc_dtau = Eigen::MatrixXd::Zero(model.nv, model.nv);
//     Eigen::VectorXd DTC_bar = Eigen::VectorXd::Zero(model.nv);
//     Eigen::VectorXd D_ddq = Eigen::VectorXd::Zero(model.nv);
//     Eigen::VectorXd DTD_ddq = Eigen::VectorXd::Zero(model.nv);
// 
//     Eigen::MatrixXd dCbar_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
//     Eigen::VectorXd Cbar_dot = Eigen::VectorXd::Zero(model.nv);
//     Eigen::MatrixXd rnea_partial_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
//     Eigen::MatrixXd rnea_partial_da = Eigen::MatrixXd::Zero(model.nv, model.nv);
// 
//     double *inputValue = mxGetPr(prhs[4]); // 5th input argument, C++ indexes start from 0
// 
//     // Assuming the input is a 1D array, print its values
//     int numElements = mxGetNumberOfElements(prhs[4]);
//     for (int i = 0; i < numElements; i++) {
// //         mexPrintf("%f\n", inputValue[i]); // print double value
//         std::cout << inputValue[i];
//     }
// //     std::cout << (double*)mxGetData(prhs[4]);
// 
//     for (size_t i = 0; i < num_samples; i++) {
//         // Setup joint configuration as well as joint velocity and torque
//         copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
//         copyPointerToEigenVector(v, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);
//         copyPointerToEigenVector(acc, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
//         
//         ////// Compute FD derivatives
//         // Computes the forward dynamics (ABA) derivatives for all the joints of the robot
//         computeABADerivatives(model, data, q, v, zeros_, djoint_acc_dq, djoint_acc_dv, djoint_acc_dtau);
// 
// 
//         // Obtain the Mass matrix and dM/dq
//         Eigen::MatrixXd M = Eigen::MatrixXd::Zero(model.nv,model.nv);
// 
//         
//         for (size_t j = 0; j < model.nv; j++) {
//             for (size_t k = j + 1; k < model.nv; k++) {
//                 M(k, j) = M(j, k);
//             }
//         }
// 
//         ////// Compute big coriolis matrix C_bar
//         nonLinearEffects(model,data,q,v);
// 
//         ////// Computing terms for N_{Ginv*d/dt(dL/dxd)} 
//         // Computing D_dot 
//         // TBD
// 
//         //Computing Cbar_dot
//         computeRNEADerivatives(model, data, q, v, zeros_, dCbar_dq,rnea_partial_dv,rnea_partial_da); //To compute dCbar_dq = dC/dq*qd + dg/dq
//         Cbar_dot = dCbar_dq*v;
// 
//         // Copy result to output array
//         copyEigenVectorToPointer((double*)mxGetData(plhs[0]), data.ddq, model.nv, i * model.nv);
//         if (nlhs > 1) {
//             copyEigenMatrixToPointer((double*)mxGetData(plhs[1]), djoint_acc_dq, model.nv, model.nv, i * model.nv * model.nv);
//             copyEigenMatrixToPointer((double*)mxGetData(plhs[2]), djoint_acc_dv, model.nv, model.nv, i * model.nv * model.nv);
//             copyEigenMatrixToPointer((double*)mxGetData(plhs[3]), djoint_acc_dtau, model.nv, model.nv, i * model.nv * model.nv);
//             copyEigenVectorToPointer((double*)mxGetData(plhs[4]), data.nle, model.nv, i * model.nv); // C_bar
//             copyEigenMatrixToPointer((double*)mxGetData(plhs[5]), M, model.nv, model.nv, i * model.nv * model.nv); // D
//             copyEigenVectorToPointer((double*)mxGetData(plhs[6]), Cbar_dot, model.nv, i * model.nv); // Cbar_dot
//             
//         }
//     }
}