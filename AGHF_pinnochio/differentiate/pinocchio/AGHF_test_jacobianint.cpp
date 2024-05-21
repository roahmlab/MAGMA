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

void copyPointerToEigenMatrix(Eigen::MatrixXd& a, double* b, size_t m, size_t n, size_t offset = 0) {
    for (size_t i = 0; i < m; i++) {
        for (size_t j = 0; j < n; j++) {
            a(i,j) = b[j * m + i + offset];
        }
    }
}

void copyPointerToEigenTensor3D(Eigen::Tensor<double, 3>& tensor, const double* ptr, long int dim1, long int dim2, long int dim3) {
    for (long int k = 0; k < dim3; ++k) {
        for (long int j = 0; j < dim2; ++j) {
            for (long int i = 0; i < dim1; ++i) {
                tensor(i, j, k) = ptr[(k * dim2 + j) * dim1 + i];
                // std::cout << "(i,j,k) = (" << i << "," << j << "," << k << ")" << std::endl;
                // std::cout << tensor(i,j,k) << std::endl;
            }
        }
    }
}

void copyEigenTensor3DToPointer(double* ptr, const Eigen::Tensor<double, 3>& tensor, long int dim1, long int dim2, long int dim3) {
    for (long int k = 0; k < dim3; ++k) {
        for (long int j = 0; j < dim2; ++j) {
            for (long int i = 0; i < dim1; ++i) {
                ptr[(k * dim2 + j) * dim1 + i] = tensor(i, j, k);
            }
        }
    }
}

void copyPointerToEigenTensor4D(Eigen::Tensor<double, 4>& tensor, const double* ptr, long int dim1, long int dim2, long int dim3, long int dim4) {
    for (long int l = 0; l < dim4; ++l) {
        for (long int k = 0; k < dim3; ++k) {
            for (long int j = 0; j < dim2; ++j) {
                for (long int i = 0; i < dim1; ++i) {
                    tensor(i, j, k, l) = ptr[((l * dim3 + k) * dim2 + j) * dim1 + i];
                    // std::cout << "(i,j,k,l) = (" << i << "," << j << "," << k << l << ")" << std::endl;
                    // std::cout << tensor(i,j,k,l) << std::endl;
                }
            }
        }
    }
}

void copyEigenTensor4DToPointer(double* ptr, const Eigen::Tensor<double, 4>& tensor, long int dim1, long int dim2, long int dim3, long int dim4) {
    for (long int l = 0; l < dim4; ++l) {
        for (long int k = 0; k < dim3; ++k) {
            for (long int j = 0; j < dim2; ++j) {
                for (long int i = 0; i < dim1; ++i) {
                    ptr[((l * dim3 + k) * dim2 + j) * dim1 + i] = tensor(i, j, k, l);
                }
            }
        }
    }
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) {
    using namespace pinocchio;

    if (nrhs != 11) {
        std::cout << nrhs;
        mexErrMsgTxt("Expect 11 inputs: urdf_filename, k_num, j_type_val, xp1, xp2, xdp1, xdp2, xddp1, xddp2, D_ps, D2_ps!\n");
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

    size_t num_samples = 0;
    size_t q_m = mxGetM(prhs[3]);
    size_t q_n = mxGetN(prhs[3]);
    size_t v_m = mxGetM(prhs[4]);
    size_t v_n = mxGetN(prhs[4]);
    size_t xdp1_m = mxGetM(prhs[5]);
    size_t xdp1_n = mxGetN(prhs[5]);
    size_t xdp2_m = mxGetM(prhs[6]);
    size_t xdp2_n = mxGetN(prhs[6]);
    size_t xddp1_m = mxGetM(prhs[7]);
    size_t xddp1_n = mxGetN(prhs[7]);
    size_t xddp2_m = mxGetM(prhs[8]);
    size_t xddp2_n = mxGetN(prhs[8]);
    size_t D_ps_m = mxGetM(prhs[9]);
    size_t D_ps_n = mxGetN(prhs[9]);
    size_t D2_ps_m = mxGetM(prhs[10]);
    size_t D2_ps_n = mxGetN(prhs[10]);

    if (q_n != model.nv || v_n != model.nv || xdp1_n != model.nv ||
        xdp2_n != model.nv || xddp1_n != model.nv || xddp2_n != model.nv) {
        mexPrintf("Expect matrices with %d columns!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    
    if (q_m != v_m || q_m != xdp1_m || q_m != xdp2_m ||
       q_m != xddp1_m || q_m != xddp2_m || v_m != xdp1_m ||
        v_m != xdp2_m || v_m != xddp1_m || v_m != xddp2_m ||
       xdp1_m != xdp2_m || xdp1_m != xddp1_m || xdp1_m != xddp2_m ||
       xdp2_m != xddp1_m || xdp2_m != xddp2_m || xddp1_m != xddp2_m) {
        mexErrMsgTxt("Expect 6 matrices with same number of rows!\n");
    }    
    else {
        num_samples = q_m;
    }
    // model.nv = 3;
    // num_samples = 1;
    
    mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
    plhs[0] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[1] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[3] = mxCreateNumericMatrix(2*q_n*D_ps_n, 2*q_n*D_ps_n, mxDOUBLE_CLASS, mxREAL); //NMT_jac
    plhs[4] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
    plhs[5] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
    
    // Allocate joint configuration as well as joint velocity and torque

    Eigen::MatrixXd q = Eigen::MatrixXd::Zero(q_m, q_n);
    Eigen::MatrixXd v = Eigen::MatrixXd::Zero(v_m, v_n);
    Eigen::MatrixXd xdp1 = Eigen::MatrixXd::Zero(xdp1_m, xdp1_n);
    Eigen::MatrixXd xdp2 = Eigen::MatrixXd::Zero(xdp2_m, xdp2_n);
    Eigen::MatrixXd xddp1 = Eigen::MatrixXd::Zero(xddp1_m, xddp1_n);
    Eigen::MatrixXd xddp2 = Eigen::MatrixXd::Zero(xddp2_m, xddp2_n);

    Eigen::MatrixXd x = Eigen::MatrixXd::Zero(q_m, 2*q_n);
    Eigen::MatrixXd xd = Eigen::MatrixXd::Zero(v_m, 2*v_n);
    Eigen::MatrixXd xdd = Eigen::MatrixXd::Zero(xdp2_m, 2*xdp2_n);

    Eigen::MatrixXd NMT_jac = Eigen::MatrixXd::Zero(2*q_n*D_ps_n, 2*q_n*D_ps_n);

    // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
    Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(model.nv);

    //Allocate vector for storing ddq for subsequent calculations
    Eigen::VectorXd ddq = Eigen::VectorXd::Zero(model.nv);

    // Allocate Matrices for D and D_dot: Mass matrix terms
    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(model.nv, model.nv);
    Eigen::MatrixXd D_dot = Eigen::MatrixXd::Zero(model.nv, model.nv);

    // Allocate Matrices for D_ps and D2_ps: Differentiation matrix terms
    Eigen::MatrixXd D_ps = Eigen::MatrixXd::Zero(D_ps_m, D_ps_n);
    Eigen::MatrixXd D2_ps = Eigen::MatrixXd::Zero(D2_ps_m, D2_ps_n);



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
    // Eigen::Tensor<double, 3> tensor(2, 2, 2);

    Eigen::Tensor<double, 3> dtau2_dq(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 3> dtau2_dv(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 3> dtau2_dqv(model.nv, model.nv, model.nv);
    Eigen::Tensor<double, 3> dtau_dadq(model.nv, model.nv, model.nv);

    // Assign values to the tensor. We'll simply fill it with numbers 1 to 8 for clarity.
    // tensor.setValues({{{1.0, 5.0}, {3.0, 7.0}},  // First slice (z=1)
    //                   {{2.0, 6.0}, {4.0, 8.0}}}); // Second slice (z=2)

    //############################################### HERRERERREREE
    // Setup joint configuration as well as joint velocity and torque
    
    copyPointerToEigenMatrix(q, (double*)mxGetData(prhs[3]), q_m, q_n, 0);
    copyPointerToEigenMatrix(v, (double*)mxGetData(prhs[4]), v_m, v_n, 0);
    copyPointerToEigenMatrix(xdp1, (double*)mxGetData(prhs[5]), xdp1_m, xdp1_n, 0);
    copyPointerToEigenMatrix(xdp2, (double*)mxGetData(prhs[6]), xdp2_m, xdp2_n, 0);
    copyPointerToEigenMatrix(xddp1, (double*)mxGetData(prhs[7]), xddp1_m, xddp1_n, 0);
    copyPointerToEigenMatrix(xddp2, (double*)mxGetData(prhs[8]), xddp2_m, xddp2_n, 0);
    copyPointerToEigenMatrix(D_ps, (double*)mxGetData(prhs[9]), D_ps_m, D_ps_n, 0);
    copyPointerToEigenMatrix(D2_ps, (double*)mxGetData(prhs[10]), D2_ps_m, D2_ps_n, 0);
    
    // Instantiate AGHFPybind 
    // std::cout << "Differentiation matrices" << std::endl;
    // std::cout << D_ps << std::endl;
    // std::cout << D2_ps << std::endl;
    AghfPybindWrapper aghfWrapper(urdf_filename, k_val, j_type_val, D_ps, D2_ps);

    // Update entries for x,xd,xdd
    x << q, v;
    xd << xdp1, xdp2;
    xdd << xddp1, xddp2;
    
    // std::cout << "Made it to get_NMT_jac function call. About to go inside now" << std::endl;
    // std::cout << x.rows() << std::endl;
    // std::cout << x.cols() << std::endl;
    
    // Test get_NMT_jac function
    aghfWrapper.get_NMT_jac(x,xd,xdd,num_samples,NMT_jac);
    // std::cout << "Made it out of get_NMT_jac function call" << std::endl;

    copyEigenMatrixToPointer((double*)mxGetData(plhs[3]), NMT_jac, 2*q_n*D_ps_n, 2*q_n*D_ps_n, 0);

}