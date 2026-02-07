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
    using namespace pinocchio;

    if (nrhs != 5) {
        mexErrMsgTxt("Expect 5 inputs: urdf_filename, q, qd, qdd and qddd!\n");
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
    size_t v_m = mxGetM(prhs[2]);
    size_t v_n = mxGetN(prhs[2]);
    size_t qdd_m = mxGetM(prhs[3]);
    size_t qdd_n = mxGetN(prhs[3]);
    size_t qddd_m = mxGetM(prhs[4]);
    size_t qddd_n = mxGetN(prhs[4]);

    if (q_m != model.nv || v_m != model.nv || qdd_m != model.nv ||  qddd_m != model.nv) {
        mexPrintf("Expect matrix with %d rows!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    if (q_n != v_n || q_n != qdd_n || q_n != qddd_n || v_n != qdd_n || v_n != qddd_n || qdd_n != qddd_n) {
        mexErrMsgTxt("Expect 3 matrix with same number of columns!\n");
    }    
    else {
        num_samples = q_n;
    }

    plhs[0] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);

    if (nlhs > 1) {
        mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
        plhs[1] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[3] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[4] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[5] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[6] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[7] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[8] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[9] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[10] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
        plhs[11] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[12] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[13] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        plhs[14] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
     
    }
    
    // Allocate joint configuration as well as joint velocity, acceleration and jerk (qddd)
    Eigen::VectorXd q = randomConfiguration(model);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd acc = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd dddq = Eigen::VectorXd::Zero(model.nv);


    // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
    Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(model.nv);

//     //Allocate vector for storing ddq for subsequent calculations
//     Eigen::VectorXd ddq = Eigen::VectorXd::Zero(model.nv);


    // Allocate result container
    Eigen::MatrixXd djoint_acc_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd djoint_acc_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd djoint_acc_dtau = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::VectorXd DTC_bar = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd D_ddq = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd DTD_ddq = Eigen::VectorXd::Zero(model.nv);

    Eigen::MatrixXd D_dot = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd dCbar_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::VectorXd Cbar_dot = Eigen::VectorXd::Zero(model.nv);
    Eigen::MatrixXd rnea_partial_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd rnea_partial_da = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd D_dot_dg_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd dg_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);

    Eigen::VectorXd DTD_dot_dq = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd DTD_dddq = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd DT_Cbar_dot = Eigen::VectorXd::Zero(model.nv);

    for (size_t i = 0; i < num_samples; i++) {
        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
        copyPointerToEigenVector(v, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);
        copyPointerToEigenVector(acc, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
        copyPointerToEigenVector(dddq, (double*)mxGetData(prhs[4]), model.nv, i * model.nv);
        
        ////// Compute FD derivatives
        // Computes the forward dynamics (ABA) derivatives for all the joints of the robot
        computeABADerivatives(model, data, q, v, zeros_, djoint_acc_dq, djoint_acc_dv, djoint_acc_dtau);
//         ddq = data.ddq

        ////// Compute Mass Matrix with CRBA
        // Computes the forward dynamics (CRBA)
        crba(model, data, q);

        // pinocchio only provides the upper triangle portion, we will fill in lower triangle portion here.
        Eigen::MatrixXd M = data.M;

        for (size_t j = 0; j < model.nv; j++) {
            for (size_t k = j + 1; k < model.nv; k++) {
                M(k, j) = M(j, k);
            }
        }

        ////// Compute big coriolis matrix C_bar
        nonLinearEffects(model,data,q,v);
//         C_bar = data.nle

        ////// Compute gravity term for subsquent subtractions
        computeGeneralizedGravity(model,data,q);
//         g = data.g

            
        ////// Extra computations for N_{p2,p3,p4} to see if those are faster than matrix multiplication

        //Compute D'*C_bar (note C_bar = data.nle)
        rnea(model,data,q,zeros_,data.nle);
        DTC_bar = data.tau - data.g;

        //Compute D'*D*ddq
        rnea(model,data,q,zeros_,acc);
        D_ddq = data.tau - data.g; //computing D*ddq

        rnea(model,data,q,zeros_,D_ddq);
        DTD_ddq = data.tau - data.g; //computing D'*D*ddq


        ////// Computing terms for N_{Ginv*d/dt(dL/dxd)} 
        // Computing D_dot
        computeRNEADerivatives(model, data, q, zeros_, v, D_dot_dg_dq,rnea_partial_dv,rnea_partial_da); //To compute dD/dq*qd + dg/dq
        computeRNEADerivatives(model, data, q, zeros_, zeros_, dg_dq,rnea_partial_dv,rnea_partial_da); //To compute dg/dq   
        D_dot = D_dot_dg_dq - dg_dq;

        //Computing Cbar_dot
        computeRNEADerivatives(model, data, q, v, zeros_, dCbar_dq,rnea_partial_dv,rnea_partial_da); //To compute dCbar_dq = dC/dq*qd + dg/dq
        Cbar_dot = dCbar_dq*v + rnea_partial_dv*acc;

        ////// Extra computations for N_{Ginv*d/dt(dL/dxd)} to see if those are faster than matrix multiplication
        //Compute D'*D_dot*ddq
        rnea(model,data,q,zeros_,D_dot*acc);
        DTD_dot_dq = data.tau - data.g; 

        //Compute D'*D*dddq
        rnea(model,data,q,zeros_,dddq);
//         D_dddq = data.tau - data.g; // Compute D*dddq

        rnea(model,data,q,zeros_,data.tau - data.g);
        DTD_dddq = data.tau - data.g; // Compute D'*D*dddq

        //Compute D'*Cbar_dot
        rnea(model,data,q,zeros_,Cbar_dot);
        DT_Cbar_dot = data.tau - data.g; 


        // Copy result to output array
        copyEigenVectorToPointer((double*)mxGetData(plhs[0]), data.ddq, model.nv, i * model.nv);
        if (nlhs > 1) {
            copyEigenMatrixToPointer((double*)mxGetData(plhs[1]), djoint_acc_dq, model.nv, model.nv, i * model.nv * model.nv);
            copyEigenMatrixToPointer((double*)mxGetData(plhs[2]), djoint_acc_dv, model.nv, model.nv, i * model.nv * model.nv);
            copyEigenMatrixToPointer((double*)mxGetData(plhs[3]), djoint_acc_dtau, model.nv, model.nv, i * model.nv * model.nv);
            copyEigenVectorToPointer((double*)mxGetData(plhs[4]), data.nle, model.nv, i * model.nv); // C_bar
            copyEigenMatrixToPointer((double*)mxGetData(plhs[5]), M, model.nv, model.nv, i * model.nv * model.nv); // D
            copyEigenVectorToPointer((double*)mxGetData(plhs[6]), data.g, model.nv, i * model.nv); // g
            copyEigenVectorToPointer((double*)mxGetData(plhs[7]), DTC_bar, model.nv, i * model.nv); // D'*C_bar
            copyEigenVectorToPointer((double*)mxGetData(plhs[8]), D_ddq, model.nv, i * model.nv); // D*ddq
            copyEigenVectorToPointer((double*)mxGetData(plhs[9]), DTD_ddq, model.nv, i * model.nv); // D'*D*ddq
            copyEigenMatrixToPointer((double*)mxGetData(plhs[10]), D_dot, model.nv, model.nv, i * model.nv * model.nv); // D_dot
            copyEigenVectorToPointer((double*)mxGetData(plhs[11]), Cbar_dot, model.nv, i * model.nv); // Cbar_dot
            copyEigenVectorToPointer((double*)mxGetData(plhs[12]), DTD_dot_dq, model.nv, i * model.nv); // D'*D_dot*ddq
            copyEigenVectorToPointer((double*)mxGetData(plhs[13]), DTD_dddq, model.nv, i * model.nv); // D'*D*dddq
            copyEigenVectorToPointer((double*)mxGetData(plhs[14]), DT_Cbar_dot, model.nv, i * model.nv); // D'*Cbar_dot
    
        }
    }
}