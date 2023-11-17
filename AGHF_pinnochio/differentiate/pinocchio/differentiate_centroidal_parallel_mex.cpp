#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/multibody/model.hpp"
#include "pinocchio/multibody/data.hpp"
#include "pinocchio/multibody/joint/joint-spherical.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/centroidal.hpp"
#include "pinocchio/algorithm/centroidal-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/center-of-mass.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"

#include <iostream>
#include <fstream>
#include <chrono>

#include <omp.h>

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

void copyEigenMatrixToPointer(double* a, Eigen::MatrixXd b, size_t m, size_t n, size_t offset = 0) {
    for (size_t i = 0; i < m; i++) {
        for (size_t j = 0; j < n; j++) {
            a[j * m + i + offset] = b(i,j);
        }
    }
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) {
    using namespace pinocchio;

    if (nrhs != 4) {
        mexErrMsgTxt("Expect 4 inputs: urdf_filename, q, qd, qdd!\n");
    }
    
    const std::string urdf_filename = mxArrayToString(prhs[0]);
    
    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename,model);
    
    // Build a data related to model
    Data data(model);

    size_t num_samples = 0;
    size_t q_m = mxGetM(prhs[1]);
    size_t q_n = mxGetN(prhs[1]);
    size_t v_m = mxGetM(prhs[2]);
    size_t v_n = mxGetN(prhs[2]);
    size_t a_m = mxGetM(prhs[3]);
    size_t a_n = mxGetN(prhs[3]);

    if (q_m != model.nv || v_m != model.nv || a_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    if (q_n != v_n || q_n != a_n || v_n != a_n) {
        mexErrMsgTxt("Expect 3 matrix with same number of columns!\n");
    }
    else {
        num_samples = q_n;
    }

    plhs[0] = mxCreateNumericMatrix(6, num_samples, mxDOUBLE_CLASS, mxREAL);

    if (nlhs > 1) {
        plhs[1] = mxCreateNumericMatrix(6, num_samples, mxDOUBLE_CLASS, mxREAL);
    }

    if (nlhs > 2) {
        mwSize dims[3] = {6, (mwSize)model.nv, num_samples};
        plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[3] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    }

    if (nlhs > 4) {
        mwSize dims[3] = {6, (mwSize)model.nv, num_samples};
        plhs[4] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[5] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[6] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    }

    size_t i = 0;

    #pragma omp parallel for shared(prhs, plhs, model, data) private(i) schedule(dynamic)
    for (i = 0; i < num_samples; i++) {
        // Allocate joint configuration as well as joint velocity and torque
        Eigen::VectorXd q = randomConfiguration(model);
        Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
        Eigen::VectorXd a = Eigen::VectorXd::Zero(model.nv);
    
        // Allocate result container
        pinocchio::Data::Matrix6x dh_dq(6, model.nv);
        pinocchio::Data::Matrix6x dhdot_dq(6, model.nv);
        pinocchio::Data::Matrix6x dhdot_dv(6, model.nv);
        pinocchio::Data::Matrix6x dhdot_da(6, model.nv);

        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
        copyPointerToEigenVector(v, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);
        copyPointerToEigenVector(a, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);

        // Computes the centroidal dynamics derivatives for all the joints of the robot
        pinocchio::computeCentroidalDynamicsDerivatives(model,data,q,v,a,
                                                        dh_dq,dhdot_dq,dhdot_dv,dhdot_da);
        pinocchio::computeCentroidalMomentum(model,data,q,v);
        pinocchio::crbaMinimal(model,data,q);
        
        // Copy result to output array
        copyEigenMatrixToPointer((double*)mxGetData(plhs[0]), data.hg.linear(), 3, 1, i * 6);
        copyEigenMatrixToPointer((double*)mxGetData(plhs[0]), data.hg.angular(), 3, 1, i * 6 + 3);
        if (nlhs > 1) {
            copyEigenMatrixToPointer((double*)mxGetData(plhs[1]), data.dhg.linear(), 3, 1, i * 6);
            copyEigenMatrixToPointer((double*)mxGetData(plhs[1]), data.dhg.angular(), 3, 1, i * 6 + 3);
        }
        if (nlhs > 2) {
            copyEigenMatrixToPointer((double*)mxGetData(plhs[2]), dh_dq, 6, model.nv, i * 6 * model.nv);
            copyEigenMatrixToPointer((double*)mxGetData(plhs[3]), data.Ag, 6, model.nv, i * 6 * model.nv);
        }
        if (nlhs > 4) {
            copyEigenMatrixToPointer((double*)mxGetData(plhs[4]), dhdot_dq, 6, model.nv, i * 6 * model.nv);
            copyEigenMatrixToPointer((double*)mxGetData(plhs[5]), dhdot_dv, 6, model.nv, i * 6 * model.nv);
            copyEigenMatrixToPointer((double*)mxGetData(plhs[6]), dhdot_da, 6, model.nv, i * 6 * model.nv);
        }
    }
}