#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/frames.hpp"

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

    if (nrhs != 2) {
        mexErrMsgTxt("Expect 2 inputs: urdf_filename, q!\n");
    }
    
    const std::string urdf_filename = mxArrayToString(prhs[0]);
    
    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename, model);
    
    // // Build a data related to model
    Data data(model);

    size_t num_samples = 0;
    size_t q_m = mxGetM(prhs[1]);
    size_t q_n = mxGetN(prhs[1]);

    if (q_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }


    num_samples = q_n;


    plhs[0] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);

    if (nlhs > 1) {
        mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
        plhs[1] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    }
    
    // Allocate joint configuration as well as joint velocity and torque
    Eigen::VectorXd q = randomConfiguration(model);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd a = Eigen::VectorXd::Zero(model.nv);

    

    for (size_t i = 0; i < num_samples; i++) {
        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);


    // Perform the forward kinematics over the kinematic tree
    forwardKinematics(model,data,q);
    framesForwardKinematics(model,data,q);
    
      // Print out the placement of each joint of the kinematic tree
    for(JointIndex joint_id = 0; joint_id < (JointIndex)model.njoints; ++joint_id)
        std::cout << std::setw(24) << std::left
                  << model.names[joint_id] << ": "
                  << std::fixed << std::setprecision(2)
                  << data.oMi[joint_id].translation().transpose()
                  << std::endl;

    for(size_t i = 0; i < model.frames.size(); ++i)
    {
    std::cout << "Position of frame " << model.frames[i].name 
            << " in world frame: "
            << data.oMf[i].translation().transpose()
            << std::endl;
    }


        // Copy result to output array
        copyEigenVectorToPointer((double*)mxGetData(plhs[0]), data.tau, model.nv, i * model.nv);
    }
}