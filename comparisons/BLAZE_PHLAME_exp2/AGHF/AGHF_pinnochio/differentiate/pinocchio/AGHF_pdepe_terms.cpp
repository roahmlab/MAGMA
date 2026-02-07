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

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) 
{
    using namespace pinocchio;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    if (nrhs != 6) {
        mexErrMsgTxt("Expect 6 inputs: urdf_filename, q, qd, xdp1, xdp2, k!\n");
    }

    const std::string urdf_filename = mxArrayToString(prhs[0]);
    
    // Load the URDF model
    Model model;
    pinocchio::urdf::buildModel(urdf_filename, model);
    
    // // Build a data related to model
    // Data data(model);

    size_t num_samples = 0;
    size_t q_m = mxGetM(prhs[1]);
    size_t q_n = mxGetN(prhs[1]);
    size_t v_m = mxGetM(prhs[2]);
    size_t v_n = mxGetN(prhs[2]);
    size_t xdp1_m = mxGetM(prhs[3]);
    size_t xdp1_n = mxGetN(prhs[3]);
    size_t qdd_m = mxGetM(prhs[4]);
    size_t qdd_n = mxGetN(prhs[4]);
    double k = mxGetScalar(prhs[5]);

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

    plhs[0] = mxCreateNumericMatrix(2*model.nv, num_samples, mxDOUBLE_CLASS, mxREAL); // dL_dx
    plhs[1] = mxCreateNumericMatrix(2*model.nv, num_samples, mxDOUBLE_CLASS, mxREAL); // dL_dxd

    
    if ( nlhs > 2 ) 
    {
        // Means we are debugging and outputting extra stuff
        int twice_NB = 2 * model.nv;
        mwSize dims_D[3] = { (mwSize)model.nv, (mwSize)model.nv, num_samples};
        mwSize dims_G[3] = { (mwSize)twice_NB, (mwSize)twice_NB, num_samples};

        plhs[2] = mxCreateNumericArray(3, dims_G, mxDOUBLE_CLASS, mxREAL); // G
        plhs[3] = mxCreateNumericArray(3, dims_D, mxDOUBLE_CLASS, mxREAL); // D
        plhs[4] = mxCreateNumericArray(3, dims_D, mxDOUBLE_CLASS, mxREAL); // D_inv
        plhs[5] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL); // C_bar
        plhs[6] = mxCreateNumericMatrix(2*model.nv, num_samples, mxDOUBLE_CLASS, mxREAL); // FD
        // plhs[6] = mxCreateNumericMatrix(1, num_samples, mxDOUBLE_CLASS, mxREAL); // L
    }

    // Allocate joint configuration as well as joint velocity and torque
    Eigen::VectorXd q = randomConfiguration(model);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp1 = Eigen::VectorXd::Zero(model.nv);
    Eigen::VectorXd xdp2 = Eigen::VectorXd::Zero(model.nv);

    // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
    Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(model.nv);

    // Allocate result container
    Eigen::MatrixXd djoint_acc_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd djoint_acc_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd djoint_acc_dtau = Eigen::MatrixXd::Zero(model.nv, model.nv);

    // Eigen::MatrixXd dCbar_dq = Eigen::MatrixXd::Zero(model.nv, model.nv);
    // Eigen::VectorXd Cbar_dot = Eigen::VectorXd::Zero(model.nv);
    // Eigen::MatrixXd dCbar_dv = Eigen::MatrixXd::Zero(model.nv, model.nv);

    MatX k_diag = MatX::Identity(model.nv, model.nv)*k;
    MatX k_inv_diag = MatX::Identity(model.nv, model.nv)/k;

    VecX FD_bot = VecX::Zero(model.nv);
    MatX dFD_dq = MatX::Zero(model.nv, model.nv);
    MatX dFD_dqd = MatX::Zero(model.nv, model.nv);

    MatX D = MatX::Zero(model.nv, model.nv);
    MatX D_inv = MatX::Zero(model.nv, model.nv);    

    VecX C_bar = VecX::Zero(model.nv);

    MatX rnea_partial_dq = MatX::Zero(model.nv, model.nv);
    MatX rnea_partial_dv = MatX::Zero(model.nv, model.nv);
    MatX rnea_partial_da = MatX::Zero(model.nv, model.nv);    

    MatX G = MatX::Zero(2*model.nv, 2*model.nv);
    G.topLeftCorner(model.nv, model.nv) = k_diag;
    MatX G_inv = MatX::Zero(2*model.nv, 2*model.nv);
    G_inv.topLeftCorner(model.nv, model.nv) = k_inv_diag;
    VecX G_inv_dL_dx = VecX::Zero(2*model.nv);
    VecX G_inv_dL_dxd = VecX::Zero(2*model.nv);

    // The terms we actually need in pdepe
    VecX dL_dx = VecX::Zero(2*model.nv);
    VecX dL_dxd = VecX::Zero(2*model.nv);

    VecX zero_vec = VecX::Zero(model.nv);

    for (size_t i = 0; i < num_samples; i++) {
        Data data(model);

        // Setup joint configuration as well as joint velocity and torque
        copyPointerToEigenVector(q, (double*)mxGetData(prhs[1]), model.nv, i * model.nv);
        copyPointerToEigenVector(v, (double*)mxGetData(prhs[2]), model.nv, i * model.nv);
        copyPointerToEigenVector(xdp1, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
        copyPointerToEigenVector(xdp2, (double*)mxGetData(prhs[4]), model.nv, i * model.nv);

        VecX xd = VecX::Zero(2 * model.nv);
        xd.head(model.nv) = xdp1;
        xd.tail(model.nv) = xdp2;

        // Get mass matrix
        // this line might not be necessary
        crba(model, data, q);
        data.M.triangularView<Eigen::StrictlyLower>() = 
            data.M.transpose().triangularView<Eigen::StrictlyLower>();
        D = data.M;

        // compute generalized forces related terms (Coriolis, centrifugal, gravity)
        computeABADerivatives(model, data, q, v, zero_vec, 
                                    dFD_dq, dFD_dqd, D_inv);
        nonLinearEffects(model, data, q, v);
        C_bar = data.nle;

        // compute drift related terms
        FD_bot = data.ddq;
        VecX FD(2 * model.nv);
        FD << v, FD_bot;        
        
        // compute derivatives of generalized forces related terms
        // computeRNEADerivatives(model, data, q, v, zero_vec, dCbar_dq, dCbar_dv, rnea_partial_da);
        // Cbar_dot = dCbar_dq*xdp1 + dCbar_dv*xdp2;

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
        computeRNEADerivatives(model, data, q, zero_vec, xdp2 - FD_bot, 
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
        // VecX drift = xd.row(i).transpose() - FD;
        VecX drift = xd - FD;
        double L = drift.transpose() * G * drift;

        G_inv_dL_dx.head(model.nv) = (p2_top + p3_top + p4_top) - M_top - T_top;
        G_inv_dL_dx.tail(model.nv) = (p2_bot + p3_bot + p4_bot) - M_bot - T_bot;

        G_inv_dL_dxd = 2 * drift;

        // Compute the terms that we actually need for pdepe
        dL_dx = G * G_inv_dL_dx;
        dL_dxd = G * G_inv_dL_dxd;
        
        // std::cout << "G_inv_dL_dx: " << G_inv_dL_dx << std::endl;
        // std::cout << "G_inv_dL_dxd: " << G_inv_dL_dxd << std::endl;

        copyEigenVectorToPointer((double*)mxGetData(plhs[0]), dL_dx, 2*model.nv, 2 * i * model.nv); // dL_dx
        copyEigenVectorToPointer((double*)mxGetData(plhs[1]), dL_dxd, 2*model.nv, 2 * i * model.nv); // dL_dxd

        // plhs[0] = mxCreateNumericMatrix(2*model.nv, num_samples, mxDOUBLE_CLASS, mxREAL); // dL_dx
        // plhs[1] = mxCreateNumericMatrix(2*model.nv, num_samples, mxDOUBLE_CLASS, mxREAL); // dL_dxd
        if ( nlhs > 2 ) 
        {
            copyEigenMatrixToPointer( (double*)mxGetData(plhs[2]), G, 2*model.nv, 2*model.nv, i * 2*model.nv * 2*model.nv);
            copyEigenMatrixToPointer( (double*)mxGetData(plhs[3]), D, model.nv, model.nv, i * model.nv * model.nv);
            copyEigenMatrixToPointer( (double*)mxGetData(plhs[4]), D_inv, model.nv, model.nv, i * model.nv * model.nv);
            copyEigenVectorToPointer( (double*)mxGetData(plhs[5]), C_bar, model.nv, i * model.nv); // C_bar
            copyEigenVectorToPointer( (double*)mxGetData(plhs[6]), FD, 2 * model.nv, 2 * i * model.nv); // C_bar
        }
    }
}