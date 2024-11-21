#ifndef PYBIND_WRAPPER_HPP
#define PYBIND_WRAPPER_HPP

#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>

#include "Spatial.h"
#include "SphereObstacleAvoidanceBarrier.h"
#include "StateLimitsBarrier.h"
#include "ActivatedSphereAvoidanceBarrier.h"
#include "ActivatedStateLimitsBarrier.h"
#include "ActivatedInputLimitsBarrier.h"
#include "tensor_utils.hpp"

// #include "ID_FO_AZA.hpp"
#include <unsupported/Eigen/KroneckerProduct> 
#include <unsupported/Eigen/CXX11/Tensor>

#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/bindings/python/parsers/urdf.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea-second-order-derivatives.hpp"

#include <iostream>
#include <fstream>
#include <chrono>
#include <memory>
#include <iomanip>
#include <vector>

namespace py = pybind11;
namespace pino = pinocchio;

class AghfPybindWrapper {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    pino::Model model;
    pino::Data data; 
    double k = 1;
    int N = 1;
    Eigen::VectorXd j_type;

    int num_ps_nodes = 1;

    std::vector<std::unique_ptr<Barriers>> barriers_vec;
    std::vector<std::unique_ptr<ActivatedBarrier>> activated_barriers_vec;
    double barrier_value;
    VecX d_barrier_dx;
    MatX dd_barrier_ddx;
    Eigen::MatrixXd matrix_zero;
    Eigen::VectorXd vector_zero;
    std::pair<VecX, MatX> barrier_deriv_and_hessian;


    Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xtree;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> I;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xup;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dXupdt;
    Eigen::Array<Vector6, 1, Eigen::Dynamic> S;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> IC;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dICdt;
    
    Eigen::VectorXd zero_vec;

    //Additional variables to compute dD_dq and ddD_ddq
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dXupdq;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> ddXupddq;
    Eigen::Array<Eigen::Tensor<double, 3>, 1, Eigen::Dynamic> dICdq;
    Eigen::Array<Eigen::Tensor<double, 4>, 1, Eigen::Dynamic> ddICddq;

    VecX q;
    VecX v;
    VecX xdp1;
    VecX xdp2;
    VecX xddp1;
    VecX xddp2;

    MatX k_diag;
    MatX k_inv_diag;

    VecX FD_bot;
    // VecX tau_zero_acc; //acceleartion corresponding to dynamics with tau = 0
    MatX dFD_dq;
    MatX dFD_dqd;

    MatX D;
    MatX D_dot;
    MatX D_inv;

    MatX C_bar;
    MatX dCbar_dq;
    VecX Cbar_dot;
    MatX dCbar_dv;
    MatX rnea_partial_dq;
    MatX rnea_partial_dv;
    MatX rnea_partial_da;

    VecX N_p2p3p4;
    
    MatX G;
    MatX G_inv;
    VecX G_inv_dL_dxd;
    VecX G_inv_d_dt_dL_dxd;
    VecX G_inv_dL_dx;
    VecX G_inv_dLprime_dx;
    VecX G_inv_d_dt_dLprime_dxd;

    // Jacobian Objects
    MatX NMT_jac;
    Eigen::Tensor<double, 3> dD_dq;
    Eigen::Tensor<double, 4> ddD_ddq;
    Eigen::Tensor<double, 3> ddC_ddq;
    Eigen::Tensor<double, 3> ddC_ddv;
    Eigen::Tensor<double, 3> ddC_dqdv;
    Eigen::Tensor<double, 3> ddC_dvdq;
    Eigen::Tensor<double, 3> dtau_dadq;
    Eigen::Tensor<double, 3> dDinv_dq;

    Eigen::Tensor<double, 3> ddID_ddq;
    Eigen::Tensor<double, 3> ddID_ddv;
    Eigen::Tensor<double, 3> ddID_dqdv;
    Eigen::Tensor<double, 3> ddID_dadq;

    Eigen::Tensor<double, 3> ddFD_ddq;
    Eigen::Tensor<double, 3> ddFD_ddv;
    Eigen::Tensor<double, 3> ddFD_dqdv;
    Eigen::Tensor<double, 3> ddFD_dtaudq;
    Eigen::Tensor<double, 3> ddFD_dvdq;

    MatX DinvTDinv;
    MatX DTD;
    Eigen::Tensor<double, 3> DinvTDinv_dxp1;
    Eigen::Tensor<double, 3> dGinv_dx;
    Eigen::Tensor<double, 3> dDdot_dq;
    VecX gamma;
    VecX alpha1;
    VecX alpha2;
    VecX D_xdp2_p_C;
    VecX Ddot_xdp2_p_D_xddp2_p_Cdot;
    MatX dgamma_dxp1;
    VecX D_2C_p_2D_xdp2;
    VecX twoC_p_2D_xdp2;
    MatX dD_dxp1_m_xdp2;

    MatX dNMT_a_dxp1; // d/dxp1 (Ginv*d/dt (dL/dxd) ) 
    MatX dNMT_a_dxp2; // d/dxp2 (Ginv*d/dt (dL/dxd) )
    MatX dNMT_b_dxp1; // d/dxp1 (Ginv * (dL/dx) )
    MatX dNMT_b_dxp2; // d/dxp2 (Ginv * (dL/dx) )

    Eigen::Tensor<double, 3> neg_ddFD_ddq_T;
    Eigen::Tensor<double, 3> neg_ddFD_dqdv_T;
    Eigen::Tensor<double, 3> neg_ddFD_ddv_T;
    Eigen::Tensor<double, 3> neg_ddFD_dvdq_T;

    MatX neg_dFD_dq_T;
    MatX neg_dFD_dv_T;

    MatX dalpha_b_block;
    MatX d_alpha1_dxp1;
    MatX d_alpha2_dxp1;
    MatX d_alpha1_dxp2;
    MatX d_alpha2_dxp2;
    MatX dD_dxp1_xp2_p_FD;
    VecX xdp2_p_FD;
    VecX GAMMA;
    Eigen::Tensor<double, 3> ddD_ddxp1_xdp2_p_FD;

    Eigen::Tensor<double, 3> d_GAMMA_block;
    Eigen::Tensor<double, 3> d_GAMMA_block_temp;
    MatX d_GAMMA_dxp1;
    MatX neg_dFD_dq;
    MatX neg_dFD_dv;
    VecX D_xdp2_p_FD;
    MatX dGAMMA_dxp1;
    VecX xdp1_m_xp2;
    MatX two_D_dC_dxp2;

    Eigen::Tensor<double, 3> dD_dxp1_dFD_xp2_temp;
    Eigen::Tensor<double, 3> dD_dxp1_dFD_xp2;

    MatX dNMT_dxp1;
    MatX dNMT_dxp2;
    MatX dNMT_dxdp1;
    MatX dNMT_dxdp2;
    MatX dNMT_dxddp1;
    MatX dNMT_dxddp2;

    MatX dNMT_dx_temp;
    MatX dNMT_dx;
    MatX dNMT_dxd;
    MatX dNMT_dxdd;

    MatX dgamma_dxdp1;
    MatX dgamma_dxdp2;
    Eigen::Tensor<double, 3> dD_dxp1_I_temp;
    Eigen::Tensor<double, 3> dD_dxp1_I;

    MatX eye_modelnv;
    MatX eye_num_ps;

    MatX D_ps; //small part of the differentiation matrix
    MatX D2_ps; // small part of the differentiation matrix squared

    Eigen::RowVectorXd kron_ones;

    MatX NMT_jac_x;
    MatX NMT_jac_xd;
    MatX NMT_jac_xdd;
    MatX temp_mat;

    MatX jac_aps;
    MatX jac_daps;
    MatX jac_ddaps; 

    AghfPybindWrapper(const std::string& urdf_filename, 
                      double k_val, 
                      const Eigen::Ref<VecX> j_type_val, 
                      Eigen::Ref<MatX> D_ps,
                      Eigen::Ref<MatX> D2_ps);

    AghfPybindWrapper(double k_val, int N_val); // constructor for double integrator and spiral system

    // Constructor for the AGHF where the lagrangian has been augmented with inequality constraints
    // that utilize an activation function \sum_i k_cons * g_i(x)^2 * S (g_i(x))
    AghfPybindWrapper(const std::string& urdf_filename, 
                      double k_val, 
                      const Eigen::Ref<VecX> j_type_val);

    //Tensor Util functions
    Eigen::Tensor<double, 3> TensorMatrixMult_3Dwith2D(Eigen::Ref<MatX> mat2D,
                                                       Eigen::Tensor<double, 3>& Tensor3D,
                                                       int Tensor_mult_dim,
                                                       int matrix_mult_dim); 

    Eigen::Tensor<double, 3> TensorMatrixMult_2Dwith3D(Eigen::Ref<MatX> mat2D,
                                                        Eigen::Tensor<double, 3>& Tensor3D,
                                                        int Tensor_mult_dim,
                                                        int matrix_mult_dim); 

    Eigen::MatrixXd TensorVectorMult_3Dwith1D(Eigen::Ref<VecX> vec1D,
                                              Eigen::Tensor<double, 3>& Tensor3D,
                                              int Tensor_mult_dim);
   
    void set_obstacles(const py::array_t<double> obstaclesInfo_inp,
                       const double tau);
    
    void set_activated_obstacles(const py::array_t<double> obstaclesInfo_inp,
                                 const double c_cons_inp,
                                 const double k_cons_inp);

    void set_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp, 
                          const Eigen::Ref<VecX> stateLimitsUpper_inp, 
                          const double tau);

    void set_activated_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                                    const Eigen::Ref<VecX> stateLimitsUpper_inp,
                                    const double c_cons_inp,
                                    const double k_cons_inp);

    void set_activated_input_limits(const Eigen::Ref<VecX> inputLimitsLower_inp,
                                    const Eigen::Ref<VecX> inputLimitsUpper_inp,
                                    const double c_cons_inp,
                                    const double k_cons_inp);

    void compute_aghf_rhs_input_constraints(const Eigen::Ref<VecX> x,
                                            const Eigen::Ref<VecX> xd,
                                            const Eigen::Ref<VecX> xdd,
                                            const double k);
    
    void update_D_D_dot(const Eigen::Ref<VecX> q, 
                        const Eigen::Ref<VecX> v); 
    
    void get_D_partials(const Eigen::Ref<VecX> q, 
                                       const Eigen::Ref<VecX> v,
                                       Eigen::Ref<MatX> D_n,
                                       Eigen::Ref<MatX> D_dot_n,
                                       Eigen::Tensor<double, 3>& dD_dq,
                                       Eigen::Tensor<double, 4>& ddD_ddq);

    void ABA_double_derivs(Eigen::Ref<MatX> dFD_dq,
                           Eigen::Ref<MatX> dFD_dqd,
                           Eigen::Ref<MatX> D_inv,
                           Eigen::Tensor<double, 3>& ddID_ddq,
                           Eigen::Tensor<double, 3>& ddID_ddv,
                           Eigen::Tensor<double, 3>& ddID_dqdv,
                           Eigen::Tensor<double, 3>& ddID_dadq,
                           Eigen::Tensor<double, 3>& ddFD_ddq,
                           Eigen::Tensor<double, 3>& ddFD_ddv,
                           Eigen::Tensor<double, 3>& ddFD_dqdv,
                           Eigen::Tensor<double, 3>& ddFD_dtaudq);

    void get_DTD_terms(Eigen::Ref<MatX> D,
                    Eigen::Ref<MatX> D_inv,
                    Eigen::Tensor<double, 3>& dDinv_dq,
                    Eigen::Ref<MatX> DTD,
                    Eigen::Ref<MatX> DinvTDinv,
                    Eigen::Tensor<double, 3>& DinvTDinv_dxp1);


    void get_dNMT_a_dxp1(Eigen::Ref<MatX> D_inv,
                           Eigen::Ref<MatX> D,
                           Eigen::Ref<MatX> D_dot,
                           Eigen::Tensor<double, 3>& ddID_ddq,
                           Eigen::Tensor<double, 3>& ddID_ddv,
                           Eigen::Tensor<double, 3>& ddID_dqdv,
                           Eigen::Tensor<double, 3>& ddID_dadq,
                           Eigen::Tensor<double, 3>& ddFD_ddq,
                           Eigen::Tensor<double, 3>& ddFD_ddv,
                           Eigen::Tensor<double, 3>& ddFD_dqdv,
                           Eigen::Tensor<double, 3>& ddFD_dtaudq);

    void update_NMT(const Eigen::Ref<MatX> x, 
                    const Eigen::Ref<MatX> xd, 
                    const Eigen::Ref<MatX> xdd, 
                    const int num_samples,
                    Eigen::Ref<MatX> NMT);

    void update_NMT_aug(const Eigen::Ref<MatX> x, 
                        const Eigen::Ref<MatX> xd, 
                        const Eigen::Ref<MatX> xdd, 
                        const int num_samples,
                        Eigen::Ref<MatX> NMT);

    void get_NMT_jac(const Eigen::Ref<MatX> x, 
                                   const Eigen::Ref<MatX> xd, 
                                   const Eigen::Ref<MatX> xdd, 
                                   const int num_samples,
                                   Eigen::Ref<MatX> NMT_jac);

    void update_NMT_doubleint(const Eigen::Ref<MatX> x,
                              const Eigen::Ref<MatX> xd,
                              const Eigen::Ref<MatX> xdd,
                              const int num_samples,
                              Eigen::Ref<MatX> NMT);

    void update_NMT_doubleint_vel_cons(const Eigen::Ref<MatX> x,
                                       const Eigen::Ref<MatX> xd,
                                       const Eigen::Ref<MatX> xdd,
                                       const int num_samples,
                                       Eigen::Ref<MatX> NMT);                              

    void update_NMT_spiral(const Eigen::Ref<MatX> x, 
                           const Eigen::Ref<MatX> xd, 
                           const Eigen::Ref<MatX> xdd, 
                           const int num_samples,
                           Eigen::Ref<MatX> NMT);

    // void update_L_barr(const Eigen::Ref<MatX> x, 
    //               const Eigen::Ref<MatX> xd, 
    //               const Eigen::Ref<MatX> xdd, 
    //               const int num_samples,
    //               Eigen::Ref<VecX> L_barr);

    // This function is for testing while developing, should not be used
    // in the release version.
    void get_NMT_barr_jac(const Eigen::Ref<MatX> x,
                          const Eigen::Ref<MatX> xd,
                          const Eigen::Ref<MatX> xdd,
                          const int num_samples,
                          Eigen::Tensor<double, 3> ddFK_ddx,
                          std::vector<Eigen::Tensor<double, 3>> joints_ddFK_ddx);
};

#endif // PYBIND_WRAPPER_HPP