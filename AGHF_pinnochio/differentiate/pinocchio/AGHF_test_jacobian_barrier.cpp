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
#include <memory>
#include <vector>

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

void copyPointerToEigenTensor3D(Eigen::Tensor<double, 3>& tensor, const double* ptr, size_t dim1, size_t dim2, size_t dim3) {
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

void copyEigenTensor3DToPointer(double* ptr, const Eigen::Tensor<double, 3>& tensor, size_t dim1, size_t dim2, size_t dim3) {
    for (long int k = 0; k < dim3; ++k) {
        for (long int j = 0; j < dim2; ++j) {
            for (long int i = 0; i < dim1; ++i) {
                ptr[(k * dim2 + j) * dim1 + i] = tensor(i, j, k);
            }
        }
    }
}

void copyPointerToEigenTensor4D(Eigen::Tensor<double, 4>& tensor, const double* ptr, size_t dim1, size_t dim2, size_t dim3, size_t dim4) {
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

void copyEigenTensor4DToPointer(double* ptr, const Eigen::Tensor<double, 4>& tensor, size_t dim1, size_t dim2, size_t dim3, size_t dim4) {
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

void copyPointerToEigenMatrix(Eigen::MatrixXd& a, double* b, size_t m, size_t n, size_t offset = 0) {
    for (size_t i = 0; i < m; i++) {
        for (size_t j = 0; j < n; j++) {
            a(i,j) = b[j * m + i + offset];
        }
    }
}


void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) {
    /*
    inputs: 
        0 urdf_filename,
        1 k_num,
        2 j_type_val, 
        3 xp1, 
        4 xp2, 
        5 xdp1,
        6 xdp2,
        7 xddp1,
        8 xddp2,
        9 k_cons,
        10 c_cons,
        11 obs_mat_values,
        12 x_max,
        13 x_min
    outputs: 
        joints_ddFK_ddx (n_joints, nv, nv, 6, num_samples)
    */

    using namespace pinocchio;

    if (nrhs != 14) {
        std::cout << nrhs;
        mexErrMsgTxt("Expected 14 inputs: urdf_filename, k_num, j_type_val, xp1, xp2, xdp1, xdp2, xddp1, xddp2, k_cons, c_cons, obs_mat_values, x_max, x_min\n");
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

    // Get dimension of the inputs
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
    size_t obs_mat_m = mxGetM(prhs[11]);
    size_t obs_mat_n = mxGetN(prhs[11]);
    size_t x_max_m = mxGetM(prhs[12]);
    size_t x_max_n = mxGetN(prhs[12]);
    size_t x_min_m = mxGetM(prhs[13]);
    size_t x_min_n = mxGetN(prhs[13]);    

    // dimension check of state vectors
    if (q_n != model.nv || v_n != model.nv || xdp1_n != model.nv ||
        xdp2_n != model.nv || xddp1_n != model.nv || xddp2_n != model.nv) {
        mexPrintf("Expect matrices with %d columns!\n", model.nv);
        mexErrMsgTxt("\n");
    }

    // Dimension check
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

    // TODO: make sure obstacles has the appropriate shape
    // TODO: make sure x_max, x_min have the appropriate shapes    


    // Instantiate the wrapper
    AghfPybindWrapper aghfWrapper(urdf_filename, k_val, j_type_val);

    // Compute the Hessian of the FK (nFrames, nv, nv, 6)


    // Declare variables that will be modified by the wrapper
    Eigen::Tensor<double, 3> ddFK_ddx(6,model.nv,model.nv);
    ddFK_ddx.setZero();
    std::vector< Eigen::Tensor<double, 3> > joints_ddFK_ddx; // It will be a better idea to store points to the tensor

    // Create numeric array for the output to matlab
    mwSize tensor3dims[3] = {6, (mwSize)model.nv, (mwSize)model.nv};
    mwSize dims[4] = {(mwSize)model.nv, (mwSize)model.nv, 6, num_samples};
    plhs[0] = mxCreateNumericArray(3, tensor3dims, mxDOUBLE_CLASS, mxREAL);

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

    // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
    Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(model.nv);
    

    // Load other variables from pointer to matlab array to a c++ container
    copyPointerToEigenMatrix(q, (double*)mxGetData(prhs[3]), q_m, q_n, 0);
    copyPointerToEigenMatrix(v, (double*)mxGetData(prhs[4]), v_m, v_n, 0);
    copyPointerToEigenMatrix(xdp1, (double*)mxGetData(prhs[5]), xdp1_m, xdp1_n, 0);
    copyPointerToEigenMatrix(xdp2, (double*)mxGetData(prhs[6]), xdp2_m, xdp2_n, 0);
    copyPointerToEigenMatrix(xddp1, (double*)mxGetData(prhs[7]), xddp1_m, xddp1_n, 0);
    copyPointerToEigenMatrix(xddp2, (double*)mxGetData(prhs[8]), xddp2_m, xddp2_n, 0);

    std::cout << "q:" << q << std::endl;
    // Update entries for x,xd,xdd
    x << q, v;
    xd << xdp1, xdp2;
    xdd << xddp1, xddp2; 

    std::cout << "x:" << x << std::endl;

    std::cout << "Got here" << std::endl;

    aghfWrapper.get_NMT_barr_jac(x, xd, xdd, num_samples, ddFK_ddx, joints_ddFK_ddx);
    
    std::cout << "Got here 2" << std::endl;
    copyEigenTensor3DToPointer((double*)mxGetData(plhs[0]), ddFK_ddx, 6, model.nv, model.nv);

}