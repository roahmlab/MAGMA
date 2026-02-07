#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/aba.hpp"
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

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) 
{
    using namespace pinocchio;

    if (nrhs != 5) {
      mexErrMsgTxt("Expect 6 inputs: urdf_filename, xp1, xp2, xdp1, xdp2!\n");
    }
    
    const std::string urdf_filename = mxArrayToString(prhs[0]);
       
    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename, model);
    
    // // Build a data related to model
    Data data(model);

    size_t xp1_m = mxGetM(prhs[1]); // number of rows
    size_t xp1_n = mxGetN(prhs[1]); // number of columns
    size_t xp2_m = mxGetM(prhs[2]);
    size_t xp2_n = mxGetN(prhs[2]);
    size_t xdp1_m = mxGetM(prhs[3]);
    size_t xdp1_n = mxGetN(prhs[3]);
    size_t xdp2_m = mxGetM(prhs[4]);
    size_t xdp2_n = mxGetN(prhs[4]);

    if (xp1_m != model.nv || xp2_m != model.nv || xdp1_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    if (xp1_n != xp2_n || xp1_n != xdp1_n || xp2_n != xdp1_n) {
        mexErrMsgTxt("Expect 3 matrix with same number of columns!\n");
    }

    plhs[0] = mxCreateNumericMatrix(2*model.nv, 2*model.nv, mxDOUBLE_CLASS, mxREAL); // F_bar_inv
    plhs[1] = mxCreateNumericMatrix(2*model.nv, 1, mxDOUBLE_CLASS, mxREAL);// F_d

    // Allocate joint configuration as well as joint velocity and torque
    Eigen::VectorXd xp1 = randomConfiguration(model);
    Eigen::VectorXd xp2 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp1 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp2 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd Fd = Eigen::VectorXd::Zero(2*model.nv);
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(model.nv);
    Eigen::MatrixXd F_bar_inv = Eigen::MatrixXd::Identity(2*model.nv, 2*model.nv);

    // Setup joint configuration as well as joint velocity and torque
    copyPointerToEigenVector(xp1, (double*)mxGetData(prhs[1]), model.nv, 0);
    copyPointerToEigenVector(xp2, (double*)mxGetData(prhs[2]), model.nv, 0);
    copyPointerToEigenVector(xdp1, (double*)mxGetData(prhs[3]), model.nv, 0);
    copyPointerToEigenVector(xdp2, (double*)mxGetData(prhs[4]), model.nv, 0);

    // Computes the forward dynamics (ABA) for all the joints of the robot using xp1 and xp2
    // xp1 is a proxy for q and xp2 is a proxy for v
    aba(model, data, xp1, xp2, tau);
    Fd.segment(0, model.nv) = xp2;
    Fd.segment(model.nv, model.nv) = data.ddq;

    // Compute F_bar inverse
    crba(model, data, xp1);
    // pinocchio only provides the upper triangle portion, we will fill in lower triangle portion here.
    Eigen::MatrixXd M = data.M;
        for (size_t j = 0; j < model.nv; j++) {
            for (size_t k = j + 1; k < model.nv; k++) {
                M(k, j) = M(j, k);
            }
        }
    F_bar_inv.block(model.nv, model.nv, model.nv, model.nv) = M;

    // Store the results (F_bar_inv, Fd)
    copyEigenMatrixToPointer((double*)mxGetData(plhs[0]), F_bar_inv, 2*model.nv, 2*model.nv, 0); // F_bar_inv
    copyEigenVectorToPointer((double*)mxGetData(plhs[1]), Fd, 2*model.nv, 0); // Fd
}