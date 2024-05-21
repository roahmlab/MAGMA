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

void copyPointerToEigenTensor3D(Eigen::Tensor<double, 3>& tensor, const double* ptr, size_t dim1, size_t dim2, size_t dim3) {
    for (size_t k = 0; k < dim3; ++k) {
        for (size_t j = 0; j < dim2; ++j) {
            for (size_t i = 0; i < dim1; ++i) {
                tensor(i, j, k) = ptr[(k * dim2 + j) * dim1 + i];
                // std::cout << "(i,j,k) = (" << i << "," << j << "," << k << ")" << std::endl;
                // std::cout << tensor(i,j,k) << std::endl;
            }
        }
    }
}

void copyEigenTensor3DToPointer(double* ptr, const Eigen::Tensor<double, 3>& tensor, size_t dim1, size_t dim2, size_t dim3) {
    for (size_t k = 0; k < dim3; ++k) {
        for (size_t j = 0; j < dim2; ++j) {
            for (size_t i = 0; i < dim1; ++i) {
                ptr[(k * dim2 + j) * dim1 + i] = tensor(i, j, k);
            }
        }
    }
}

void copyPointerToEigenTensor4D(Eigen::Tensor<double, 4>& tensor, const double* ptr, size_t dim1, size_t dim2, size_t dim3, size_t dim4) {
    for (size_t l = 0; l < dim4; ++l) {
        for (size_t k = 0; k < dim3; ++k) {
            for (size_t j = 0; j < dim2; ++j) {
                for (size_t i = 0; i < dim1; ++i) {
                    tensor(i, j, k, l) = ptr[((l * dim3 + k) * dim2 + j) * dim1 + i];
                    // std::cout << "(i,j,k,l) = (" << i << "," << j << "," << k << l << ")" << std::endl;
                    // std::cout << tensor(i,j,k,l) << std::endl;
                }
            }
        }
    }
}

void copyEigenTensor4DToPointer(double* ptr, const Eigen::Tensor<double, 4>& tensor, size_t dim1, size_t dim2, size_t dim3, size_t dim4) {
    for (size_t l = 0; l < dim4; ++l) {
        for (size_t k = 0; k < dim3; ++k) {
            for (size_t j = 0; j < dim2; ++j) {
                for (size_t i = 0; i < dim1; ++i) {
                    ptr[((l * dim3 + k) * dim2 + j) * dim1 + i] = tensor(i, j, k, l);
                }
            }
        }
    }
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) {
    /*
    inputs: 
        urdf_filename,
        k_num,
        j_type_val, 
        xp1, 
        xp2, 
        xdp1,
        xdp2,
        xddp1,
        xddp2,
        k_cons,
        c_cons,
        obs_mat_values,
        x_max,
        x_min
    outputs: 
        joints_ddFK_ddx (n_joints, nv, nv, 6) or (n_joints, 6, nv, nv)
    */

    using namespace pinocchio;

    if (nrhs != 14) {
        std::cout << nrhs;
        mexErrMsgTxt("Expected 12 inputs: urdf_filename, k_num, j_type_val, xp1, xp2, xdp1, xdp2, xddp1, xddp2, k_cons, c_cons, obs_mat_values, x_max, x_min\n");
    }

    const std::string urdf_filename = mxArrayToString(prhs[0]);

    // Build a data related to the model
    Data data(model);

    // input the k_val
    if (!mxIsDouble(prhs[1]) || mxIsComplex(prhs[1]) || mxGetNumberOfElements(prhs[1]) != 1) {
        mexErrMsgTxt("The second input must be a non-complex scalar double.");
    }
    const double k_val = mxGetScalar(prhs[1]);

    // get the jtype value
    Eigen::VectorXd j_type_val = Eigen::VectorXd::Zero(model.nv);
    copyPointerToEigenVector(j_type_val, (double*)mxGetData(prhs[2]), model.nv, 0);


}