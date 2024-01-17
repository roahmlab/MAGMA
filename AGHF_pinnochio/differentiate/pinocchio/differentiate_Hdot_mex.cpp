#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"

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

    if (nrhs != 3) {
        mexErrMsgTxt("Expect 3 inputs: urdf_filename, q, qd!\n");
    }
    
    const std::string urdf_filename = mxArrayToString(prhs[0]);
    
    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename, model);

    model.gravity.linear().setZero();
    
    // // Build a data related to model
    Data data(model);

    size_t num_samples = 0;
    size_t q_m = mxGetM(prhs[1]);
    size_t q_n = mxGetN(prhs[1]);
    size_t v_m = mxGetM(prhs[2]);
    size_t v_n = mxGetN(prhs[2]);

    if (q_m != model.nv || v_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    if (q_n != v_n) {
        mexErrMsgTxt("Expect 2 matrix with same number of columns!\n");
    }    
    else {
        num_samples = q_n;
    }
    
    mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
    plhs[0] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    
    // Allocate joint configuration as well as joint velocity and torque
    Eigen::VectorXd q = randomConfiguration(model);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd zeroVec = Eigen::VectorXd::Zero(model.nv);

    // Allocate result container
    Eigen::MatrixXd Hdot = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd rnea_partial_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd rnea_partial_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd rnea_partial_da = Eigen::MatrixXd::Zero(model.nv, model.nv);

    for (size_t i = 0; i < num_samples; i++) {
        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
        copyPointerToEigenVector(v, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);

        // Computes the inverse dynamics (RNEA) derivatives for all the joints of the robot
        for (size_t j = 0; j < model.nv; j++) {
            Eigen::VectorXd indicator = Eigen::VectorXd::Zero(model.nv);
            indicator(j) = 1;
            computeRNEADerivatives(model, data, q, zeroVec, indicator, rnea_partial_dq, rnea_partial_dv, rnea_partial_da);
            std::cout << "here" << std::endl;
            std::cout << rnea_partial_dq <<std::endl;
            std::cout << "zeroVec" << zeroVec << std::endl;
            std::cout << "indicator" << indicator << std::endl;
            Hdot.col(j) = rnea_partial_dq * v;
        }

        // Copy result to output array
        copyEigenMatrixToPointer((double*)mxGetData(plhs[0]), Hdot, model.nv, model.nv, i * model.nv * model.nv);
    }
}