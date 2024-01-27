#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba.hpp"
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
    using namespace pinocchio;

    if (nrhs != 6) {
      mexErrMsgTxt("Expect 6 inputs: urdf_filename, xp1, xp2, xdp1, xdp2, k!\n");
    }
    
    const std::string urdf_filename = mxArrayToString(prhs[0]);
       
    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename, model);
    
    // // Build a data related to model
    Data data(model);

    size_t num_samples = 0;
    size_t xp1_m = mxGetM(prhs[1]);
    size_t xp1_n = mxGetN(prhs[1]);
    size_t xp2_m = mxGetM(prhs[2]);
    size_t xp2_n = mxGetN(prhs[2]);
    size_t xdp1_m = mxGetM(prhs[3]);
    size_t xdp1_n = mxGetN(prhs[3]);
    size_t xdp2_m = mxGetM(prhs[4]);
    size_t xdp2_n = mxGetN(prhs[4]);
    double k = mxGetScalar(prhs[5]);

    if (xp1_m != model.nv || xp2_m != model.nv || xdp1_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    if (xp1_n != xp2_n || xp1_n != xdp1_n || xp2_n != xdp1_n) {
        mexErrMsgTxt("Expect 3 matrix with same number of columns!\n");
    }    
    else {
        num_samples = xp1_n;
    }

    plhs[0] = mxCreateNumericMatrix(1, num_samples, mxDOUBLE_CLASS, mxREAL);
    
    if (nlhs > 1) {
        plhs[1] = mxCreateNumericMatrix(2*model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[2] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);

    }
    // Allocate joint configuration as well as joint velocity and torque
    Eigen::VectorXd xp1 = randomConfiguration(model);
    Eigen::VectorXd xp2 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp1 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp2 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xd_minus_Fd = Eigen::VectorXd::Zero(2*model.nv);
    Eigen::MatrixXd G = Eigen::MatrixXd::Identity(2*model.nv,2*model.nv);
    Eigen::MatrixXd k_diag = Eigen::MatrixXd::Identity(model.nv,model.nv)*k;
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(model.nv,model.nv);
    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(model.nv, model.nv);
   


    //mexPrintf("Got here 1!\n");
    G.block(0,0,model.nv,model.nv) = k_diag;
    G.block(model.nv,model.nv,model.nv,model.nv) = I; // remember to update the bottom

    // std::cout << k_diag
    
    double L;
    //mexPrintf("Number of samples %d!\n", num_samples);
    for (size_t i = 0; i < num_samples; i++) {
        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(xp1, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
        copyPointerToEigenVector(xp2, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);
        copyPointerToEigenVector(xdp1, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
        copyPointerToEigenVector(xdp2, (double*)mxGetData(prhs[4]), model.nv, i * model.nv);
// 
        // Computes the forward dynamics (ABA) for all the joints of the robot using xp1 and xp2
        // xp1 is a proxy for q and xp2 is a proxy for v
        aba(model, data, xp1, xp2, tau);
//         
        xd_minus_Fd << xdp1 - xp2,
                       xdp2 - data.ddq;
        // this line might not be necessary
        crba(model, data, xp1);
        data.M.triangularView<Eigen::StrictlyLower>() = 
            data.M.transpose().triangularView<Eigen::StrictlyLower>();
        D = data.M;
        G.block(model.nv,model.nv,model.nv,model.nv) = D * D;
        L = xd_minus_Fd.transpose() * G * xd_minus_Fd;

        // Update the output matrix inside the loop
        ((double*)mxGetData(plhs[0]))[i] = L;
        // Copy result to output array
        if (nlhs > 1) {
        copyEigenVectorToPointer((double*)mxGetData(plhs[1]), xd_minus_Fd, 2*model.nv, 2 * i * model.nv);
        copyEigenVectorToPointer((double*)mxGetData(plhs[2]), data.ddq, model.nv, i * model.nv);
        }
    }
    //mexPrintf("Done with loop \n");
}
