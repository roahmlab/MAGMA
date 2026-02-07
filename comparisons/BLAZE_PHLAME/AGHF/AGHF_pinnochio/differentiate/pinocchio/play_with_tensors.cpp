#include "mex.h"

#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea-second-order-derivatives.hpp" 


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
    using namespace pinocchio;

    if (nrhs != 7) {
        std::cout << nrhs;
        mexErrMsgTxt("Expect 7 inputs!\n");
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
    size_t xdp1_m = mxGetM(prhs[3]);
    size_t xdp1_n = mxGetN(prhs[3]);
    size_t qdd_m = mxGetM(prhs[4]);
    size_t qdd_n = mxGetN(prhs[4]);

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

    mwSize dims[3] = {(mwSize)model.nv, (mwSize)model.nv, num_samples};
    mwSize tensor3dims[3] = {(mwSize)model.nv, (mwSize)model.nv, (mwSize)model.nv};
    mwSize tensor4dims[4] = {(mwSize)model.nv, (mwSize)model.nv, (mwSize)model.nv, (mwSize)model.nv};

    plhs[0] = mxCreateNumericArray(3, tensor3dims, mxDOUBLE_CLASS, mxREAL);
    plhs[1] = mxCreateNumericArray(4, tensor4dims, mxDOUBLE_CLASS, mxREAL);
    plhs[2] = mxCreateNumericArray(3, dims, mxDOUBLE_CLASS, mxREAL);
    plhs[3] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
    plhs[4] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
    plhs[5] = mxCreateNumericMatrix(model.nv, num_samples, mxDOUBLE_CLASS, mxREAL);
        
    // Test double derivatives allocation
    // Eigen::Tensor<double, 3, Eigen::RowMajor> Tensor;
    Eigen::Tensor<double, 3> tensor(2, 2, 2);
    Eigen::MatrixXd map_test(2,2);

    map_test << 1,2,3,4;

    // std::cout << "map_test" << std::endl;
    // std::cout << map_test << std::endl;
    // 
    // std::cout << "map_test.size()" << std::endl;
    // std::cout << map_test.size() << std::endl;

    // Flatten the matrix into a vector
    Eigen::VectorXd flatVector = Eigen::Map<const Eigen::VectorXd>(map_test.data(), map_test.size());
    // Output the flat vector
    // std::cout << "Flat vector:" << std::endl;
    // std::cout << flatVector << std::endl;

    // Reconstruct the original matrix from the flat vector
    Eigen::Map<Eigen::Matrix<double, 2, 2>> reconstructedMatrix(flatVector.data());

    // std::cout << "reconstructedMatrix:" << std::endl;
    // std::cout << reconstructedMatrix << std::endl;


    // Testing tensor contractions stuff
    Eigen::Tensor<double, 3> tensorA(3, 3, 2); // 3x3x2 tensor
    Eigen::Tensor<double, 2> tensorB(3, 5); // 3x5 tensor
    Eigen::Tensor<double, 1> S_mimic(2); // 1D tensor of length 2
    
    // (Randomly initialize the tensors with some values would be done here.)
    // tensorA.setValues({{{1}, {2}, {3}},
    //                    {{4}, {5}, {6}},
    //                    {{7}, {8}, {9}}});
    tensorA.setValues({{{1, 2}, {3, 4}, {5, 6}},
                       {{7, 8}, {9, 10}, {11, 12}},
                       {{13, 14}, {15, 16}, {17, 18}}});

    tensorB.setValues({{1, 2, 3, 4, 5},
                       {6, 7, 8, 9, 10},
                       {11, 12, 13, 14, 15}});

    S_mimic.setValues({2, 1});
    // Define the contraction mapping.
    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims_AB = {Eigen::IndexPair<int>(1, 0)};
    
    // Perform the contraction (equivalent to the front slice of tensor A multiplied with tensor B for each slice).
    // Contraction works as follows tensorA (I,J,K) x tensorB (J,L)
    // tensorA.contract(tensorB, contract_dims_AB), with contract_dims_AB = (1,0)
    // This yields tensorAxB (I,K,L)
    Eigen::Tensor<double, 3> result_AB = tensorA.contract(tensorB, contract_dims_AB);

    // std::cout << "tensorA_slice:" << std::endl;
    // std::cout << tensorA.chip<2>(0) << std::endl;
    // 
    // std::cout << "tensorB:" << std::endl;
    // std::cout << tensorB << std::endl;
    // 
    // std::cout << "result dimensions:" << std::endl;
    // std::cout << result_AB.dimensions() << std::endl;
    // 
    // std::cout << "AxB:" << std::endl;
    // std::cout << result_AB << std::endl;
    // 
    // std::cout << "slice of AxB 2:" << std::endl;
    // std::cout << result_AB.chip<1>(0) << std::endl;
    // 
    // std::cout << "slice of AxB 3:" << std::endl;
    // std::cout << result_AB.chip<1>(1) << std::endl;

    std::cout << "##############################" << std::endl;
    
    Eigen::Tensor<double, 3> test_tensor3D(model.nv, model.nv, model.nv); 
    // std::cout << "Made it here " << model.nv << " prhs[5] " << prhs[5] << std::endl;
    copyPointerToEigenTensor3D(test_tensor3D,(double*)mxGetData(prhs[5]), model.nv, model.nv, model.nv);

    // void copyPointerToEigenTensor3D(Eigen::Tensor<double, 3>& tensor, const double* ptr, size_t dim1, size_t dim2, size_t dim3)
    // copyPointerToEigenVector(q, (double*)mxGetData(prhs[3]), model.nv, i * model.nv);
    // 
    // copyPointerToEigenTensor3D(eigenTensor3D, (double*)mxGetData(prhs[5]), model.nv, model.nv, model.nv);

    std::cout << "Testing copy pointer to Tensor3D" << std::endl;
    // std::cout << test_tensor3D << std::endl;
    std::cout << test_tensor3D.chip<2>(0) << std::endl;
    // std::cout << test_tensor3D.chip<1>(1) << std::endl;

    std::cout << "##############################" << std::endl;
    std::cout << "Testing copy pointer to Tensor4D" << std::endl;

    std::cout << "Assigned 4D tensor memory" << std::endl;
    // Eigen::Tensor<double, 4> test_tensor3D(model.nv, model.nv, model.nv, model.nv);
    // Eigen::Tensor<double, 4> test_tensor4D(3, 3, 3, 2);
    // copyPointerToEigenTensor4D(test_tensor4D,(double*)mxGetData(prhs[6]), 3, 3, 3, 2);

    Eigen::Tensor<double, 4> test_tensor4D(model.nv, model.nv, model.nv, model.nv);
    copyPointerToEigenTensor4D(test_tensor4D,(double*)mxGetData(prhs[6]), model.nv, model.nv, model.nv, model.nv);
    
    std::cout << test_tensor4D.chip<3>(0).chip<2>(0) << std::endl;
    std::cout << test_tensor4D.chip<3>(1).chip<2>(0)<< std::endl;
    // std::cout << test_tensor4D.chip<3>(1).chip<2>(2) << std::endl;
    
    //Test tensor reassigment to assign values similar to matlab syntax tensor(:,:,1,1)
    Eigen::Tensor<double, 2> tensor_chiptest = test_tensor4D.chip<3>(1).chip<2>(0);
    std::cout << "tensor_chiptest_initial_assigment" << std::endl;
    std::cout << tensor_chiptest << std::endl;
    // tensor_chiptest.setConstant(15);
    // test_tensor4D.chip<3>(1).chip<2>(0) = tensor_chiptest;

    //Test 4D vs 1D tensor contraction
    // Reshape test_tensor4D to group the last two dimensions into one, leading
    // to a tensor with dimensions (A, B, N * N)
    Eigen::Tensor<double, 3> reshaped_tensor4D = test_tensor4D.reshape(Eigen::array<double, 3>({2, 2, 2 * 2}));

    // Perform the contraction of the reshaped tensor along the 2nd dimension with S_i
    // reshaped_tensor4D has dimensions (A, B, N * N), and S_i has dimensions (B)
    Eigen::array<Eigen::IndexPair<int>, 1> contract_dims = {Eigen::IndexPair<int>(1, 0)};
    Eigen::Tensor<double, 2> contracted = reshaped_tensor4D.contract(S_mimic, contract_dims);
    
    Eigen::Tensor<double, 3> contracted_tensor4D = contracted.reshape(Eigen::array<double, 3>({2, 2, 2}));
    std::cout << " Tested 4D x 1D tensor contraction" << std::endl;
    std::cout << contracted_tensor4D.chip<2>(0)<< std::endl;
    std::cout << contracted_tensor4D.chip<2>(1)<< std::endl;
    std::cout << " Tested 4D x 1D tensor contraction" << std::endl;

    /////Test tensor-matrix multiplication
    //convert a matrix to tensor without copying data
    Eigen::TensorMap<Eigen::Tensor<const double, 2>> matAsTensor(reconstructedMatrix.data(), reconstructedMatrix.rows(), reconstructedMatrix.cols());
    Eigen::array<Eigen::IndexPair<int>, 1> product_dims = {Eigen::IndexPair<int>(1, 0)};
    test_tensor4D.chip<3>(1).chip<2>(1) = matAsTensor.contract(tensor_chiptest,product_dims);
    std::cout << test_tensor4D.chip<3>(1).chip<2>(1)<< std::endl;
    

    //Test the opposite to convert a tensor to a matrix
    Eigen::Map<Eigen::Matrix<double, 2, 2>> tensAsMatrix(tensor_chiptest.data(), 2, 2);
    reconstructedMatrix = reconstructedMatrix * tensAsMatrix;
    std::cout << reconstructedMatrix << std::endl; 

    // To assign values  similar to matlab syntax tensor(:,:,1,1) = eg_mat, we need to wrap tensorSlice with TensorMap

    // Eigen::TensorMap<Eigen::Tensor<double, 2>> tensorSliceMap(test_tensor4D.chip<3>(0).chip<2>(0)., model.nv, model.nv);

    // tensorSliceMap = Eigen::MatrixXd::Identity(model.nv, model.nv).array(); 

    copyEigenTensor3DToPointer((double*)mxGetData(plhs[0]), test_tensor3D, model.nv, model.nv, model.nv);
    copyEigenTensor4DToPointer((double*)mxGetData(plhs[1]), test_tensor4D, model.nv, model.nv, model.nv, model.nv);
    
    
}