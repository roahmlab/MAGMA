#ifndef PYBIND_WRAPPER_HPP
#define PYBIND_WRAPPER_HPP

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "ActivatedAugmentedLagrangianComposite.h"
#include "ActivatedAugmentedLagrangianSphereAvoidancePenalty.h"
#include "ActivatedAugmentedLagrangianInputPenalty.h"
#include "ActivatedAugmentedLagrangianStateConstraints.h"
#include "ActivatedInputLimitsPenalty.h"
#include "ActivatedInputLimitsEndpointPenalty.h"
#include "ActivatedAccelLimitsEndpointPenalty.h"
#include "ActivatedSphereAvoidancePenalty.h"
#include "ActivatedBoxAvoidancePenalty.h"
#include "ActivatedStateLimitsPenalty.h"
#include "LowerDifferenceInequalityConstraint.h"
#include "Penalty.h"
#include "Spatial.h"
#include "SphereInequalityConstraint.h"
#include "SphereObstacleAvoidanceBarrier.h"
#include "StateLimitsBarrier.h"
#include "TrajectoryTrackingPenalty.h"
#include "UpperDifferenceInequalityConstraint.h"
#include "tensor_utils.hpp"
#include "BoxInequalityConstraint.h"
#include "ActivatedAugmentedLagrangianDynamicFeasibility.h"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <tuple>
#include <unsupported/Eigen/CXX11/Tensor>
#include <unsupported/Eigen/KroneckerProduct>
#include <vector>

#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/aba.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea-second-order-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/bindings/python/parsers/urdf.hpp"
#include "pinocchio/parsers/urdf.hpp"


namespace py = pybind11;
namespace pino = pinocchio;

class AghfPybindWrapper
{
 public:
  using VecX = Eigen::VectorXd;
  using MatX = Eigen::MatrixXd;
  using Vec3 = Eigen::Vector3d;
  using Mat3 = Eigen::Matrix3d;
  size_t n_interpolation = 0;  // Number of interpolation points


  // Augmented Lagrangian Parameters
  VecX inputLimitsLower_ALM, inputLimitsUpper_ALM;
  std::unique_ptr<ActivatedAugmentedLagrangianInputPenalty> alm_input_penalty;
  std::unique_ptr<ActivatedAugmentedLagrangianSphereAvoidancePenalty> alm_sphere_penalty;
  std::unique_ptr<ActivatedAugmentedLagrangianStateConstraints> alm_state_penalty;
  ActivatedPenaltyAugLag* alm_penalty = nullptr;
  double c_cons_ALM, k_cons_ALM;
  bool use_ALM_constraints;

  // Composite ALM methods
  std::tuple<std::vector<MatX>, std::vector<MatX>, std::vector<MatX>> get_constraint_violations();

  void create_composite_ALM_constraints();
  void add_input_constraints_to_composite(
    const Eigen::Ref<VecX> u_lower, const Eigen::Ref<VecX> u_upper,
    const double c_cons, const double k_cons);
  void add_state_constraints_to_composite(
    const Eigen::Ref<VecX> x_lower, const Eigen::Ref<VecX> x_upper,
    const double c_cons, const double k_cons);
  void add_obstacle_constraints_to_composite(
    const py::array_t<double> obstacles_info,
    const double c_cons, const double k_cons);
  void add_box_constraints_to_composite(
    const std::vector<Vec3> &box_center_mat_inp,
    const std::vector<Vec3> &box_orientation_mat_inp, 
    const std::vector<Vec3> &box_size_inp,
    const std::vector<double> &joint_sphere_radius_vec_inp,
    const double c_cons, const double k_cons);
  void add_dynamic_feasibility_constraints_to_composite(const double k_cons);
  int get_composite_constraint_count();
  std::unique_ptr<ActivatedAugmentedLagrangianComposite> alm_composite_penalty;
  pino::Model model;
  pino::Data data;

  // Model and Data to use to compute the forces at the end effector
  pino::Model model_end_joint_forces;
  pino::Data data_end_joint_forces;

  double k = 1;
  int N = 1;

  // Initializing time scale factor
  double scaling = 1;
  Eigen::VectorXd j_type;

  int num_ps_nodes = 1;

  //   std::vector<std::unique_ptr<penalty>> penalty_vec;
  //   std::vector<std::unique_ptr<ActivatedPenalty>> activated_penalty_vec;
  //   double penalty_value;
  //   VecX d_penalty_dx;
  //   MatX dd_penalty_ddx;

  //   Eigen::VectorXd zero_vec;
  //   Eigen::MatrixXd zero_mat;
  //   std::pair<VecX, MatX> penalty_deriv_and_hessian;

  // Storage of buffer of the joint radius, note: changing this member variable
  // will not change the radius used in the collision avoidance(TODO: improve this)
  std::vector<double> joint_sphere_radius_vec;

  std::vector<std::unique_ptr<Barriers>> barriers_vec;
  std::vector<std::unique_ptr<ActivatedPenalty>> activated_penalty_vec;
  std::vector<std::unique_ptr<Penalty>> penalty_vec;
  std::vector<std::unique_ptr<ActivatedPenalty>> activated_penalty_at_endpoint_vec;

  // vectors for constraint checker
  std::vector<std::unique_ptr<SphereInequalityConstraint>> sphere_ineq_cons_vec;
  std::vector<std::unique_ptr<BoxInequalityConstraint>> box_ineq_cons_vec;
  std::vector<std::unique_ptr<LowerDifferenceInequalityConstraint>> lower_diff_ineq_cons_vec;
  std::vector<std::unique_ptr<UpperDifferenceInequalityConstraint>> upper_diff_ineq_cons_vec;
  std::vector<std::unique_ptr<LowerDifferenceInequalityConstraint>> lower_diff_input_ineq_cons_vec;
  std::vector<std::unique_ptr<UpperDifferenceInequalityConstraint>> upper_diff_input_ineq_cons_vec;
  std::vector<std::unique_ptr<LowerDifferenceInequalityConstraint>> lower_diff_input_endpoint_ineq_cons_vec;
  std::vector<std::unique_ptr<UpperDifferenceInequalityConstraint>> upper_diff_input_endpoint_ineq_cons_vec;

  // vectors to store g values:
  std::vector<MatX>
      g_value_for_sphere_obs;  // 3d, first dimension correpsond to ith node,
                               // second dimension correspond to jth joint, the
                               // third dimension correspond to kth obstacle
  std::vector<MatX>
      g_value_for_upper_and_lower;  // 3d, first dimension correspond to ith
                                    // node, second dimension correspond to jth
                                    // state, for the third dimension, col 0 is
                                    // upper, col 1 is lower
  std::vector<MatX> g_value_for_input_upper_and_lower;
  std::vector<MatX> g_value_for_input_endpoint_upper_and_lower;
  std::vector<MatX> g_value_for_box_obs;  // 3d, first dimension correpsond to ith node,
                                          // second dimension correspond to jth joint, the
                                          // third dimension correspond to kth obstacle

  double penalty_value;
  VecX d_penalty_dx;
  VecX d_penalty0_dx;
  VecX d_penaltyf_dx;
  VecX d_dt_d_penalty_dxd;
  VecX d_dt_d_penalty0_dxd;
  VecX d_dt_d_penaltyf_dxd;
  MatX d_penalty_contribution_dx;
  MatX d_penalty_contribution0_dx;
  MatX d_penalty_contributionf_dx;
  MatX d_penalty_contribution_dxd;
  MatX d_penalty_contribution_dxdd;
  bool recompute_ID_2D;

  Eigen::VectorXd zero_vec;
  Eigen::MatrixXd zero_mat;
  std::pair<std::pair<VecX, VecX>, std::tuple<MatX, MatX, MatX>>
      penalty_deriv_and_hessian;

  Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xtree;
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> I;
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xup;
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> dXupdt;
  Eigen::Array<Vector6, 1, Eigen::Dynamic> S;
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> IC;
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> dICdt;

  // Additional variables to compute dH_dq and ddH_ddq
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> dXupdq;
  Eigen::Array<Matrix6, 1, Eigen::Dynamic> ddXupddq;
  Eigen::Array<Eigen::Tensor<double, 3>, 1, Eigen::Dynamic> dICdq;
  Eigen::Array<Eigen::Tensor<double, 4>, 1, Eigen::Dynamic> ddICddq;

  VecX xp1;
  VecX xp2;
  VecX xdp1;
  VecX xdp2;
  VecX xddp1;
  VecX xddp2;

  VecX x0p1;
  VecX x0dp1;
  VecX xfp1;
  VecX xfdp1;
  
  // interpolation constraints
  VecX x0;
  VecX xf;
  MatX X_mat;

  MatX k_diag;
  MatX k_inv_diag;

  VecX FD_0;  // acceleration corresponding to Forward Dynamics with tau = 0
  MatX dFD_dq;
  MatX dFD_dv;

  MatX H;
  MatX H_dot;
  MatX H_inv;

  VecX C;
  VecX C_dot;
  MatX dC_dq;
  MatX dC_dv;
  MatX dC_da;
  MatX dID_dq;
  MatX dID_dv;
  MatX dID_da;

  MatX G;
  MatX G_inv;
  VecX G_inv_dL_dxd;
  VecX G_inv_d_dt_dL_dxd;
  VecX G_inv_dL_dx;
  VecX G_inv_dLprime_dx;
  VecX G_inv_d_dt_dLprime_dxd;

  VecX Omega_1;
  VecX Omega_2;
  VecX Omega_3;
  VecX Omega_4;

  // Jacobian Objects
  MatX AGHF_jac;
  Eigen::Tensor<double, 3> dH_dq;
  Eigen::Tensor<double, 4> ddH_ddq;
  Eigen::Tensor<double, 3> ddC_ddq;
  Eigen::Tensor<double, 3> ddC_ddv;
  Eigen::Tensor<double, 3> ddC_dqdv;
  Eigen::Tensor<double, 3> ddC_dvdq;
  Eigen::Tensor<double, 3> du_dadq;
  Eigen::Tensor<double, 3> dHinv_dq;

  Eigen::Tensor<double, 3> ddID_ddq;
  Eigen::Tensor<double, 3> ddID_ddv;
  Eigen::Tensor<double, 3> ddID_dqdv;
  Eigen::Tensor<double, 3> ddID_dadq;

  Eigen::Tensor<double, 3> ddFD_ddq;
  Eigen::Tensor<double, 3> ddFD_ddv;
  Eigen::Tensor<double, 3> ddFD_dqdv;
  Eigen::Tensor<double, 3> ddFD_dudq;
  Eigen::Tensor<double, 3> ddFD_dvdq;

  MatX HinvTHinv;
  MatX HTH;
  Eigen::Tensor<double, 3> HinvTHinv_dxp1;
  Eigen::Tensor<double, 3> dGinv_dx;
  Eigen::Tensor<double, 3> dHdot_dq;

  MatX dCdot_dxp1;
  MatX dCdot_dxp2;

  VecX gamma;
  VecX alpha1;
  VecX alpha2;
  VecX H_xdp2_p_C;
  VecX Hdot_xdp2_p_H_xddp2_p_Cdot;
  MatX dgamma_dxp1;
  VecX H_2C_p_2H_xdp2;
  VecX twoC_p_2H_xdp2;
  MatX dH_dxp1_m_xdp2;

  MatX dOmega1_dxp1;    // d/dxp1 (Ginv*d/dt (dL/dxd) )
  MatX dOmega1_dxp2;    // d/dxp2 (Ginv*d/dt (dL/dxd) )
  MatX dOmega234_dxp1;  // d/dxp1 (Ginv * (dL/dx) )
  MatX dOmega234_dxp2;  // d/dxp2 (Ginv * (dL/dx) )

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
  MatX dH_dxp1_xp2_p_FD;
  VecX xdp2_p_FD;
  VecX GAMMA;
  Eigen::Tensor<double, 3> ddH_ddxp1_xdp2_p_FD;

  Eigen::Tensor<double, 3> d_GAMMA_block;
  Eigen::Tensor<double, 3> d_GAMMA_block_temp;
  MatX d_GAMMA_dxp1;
  MatX neg_dFD_dq;
  MatX neg_dFD_dv;
  VecX H_xdp2_p_FD;
  MatX dGAMMA_dxp1;
  MatX dGAMMA_dxp2;
  MatX dGAMMA_dxdp2;
  VecX xdp1_m_xp2;
  MatX two_H_dC_dxp2;

  Eigen::Tensor<double, 3> dH_dxp1_dFD_xp2_temp;
  Eigen::Tensor<double, 3> dH_dxp1_dFD_xp2;

  MatX dOmega_dxp1;
  MatX dOmega_dxp2;
  MatX dOmega_dxdp1;
  MatX dOmega_dxdp2;
  MatX dOmega_dxddp1;
  MatX dOmega_dxddp2;

  MatX dOmega_dx_temp;
  MatX dOmega_dxd_temp;
  MatX dOmega_dxdd_temp;
  MatX dOmega_dx;
  MatX dOmega_dxd;
  MatX dOmega_dxdd;
  VecX penalty_contribution;
  VecX penalty_contribution0;
  VecX penalty_contributionf;

  MatX dgamma_dxdp1;
  MatX dgamma_dxdp2;
  Eigen::Tensor<double, 3> dH_dxp1_I_temp;
  Eigen::Tensor<double, 3> dH_dxp1_I;

  MatX eye_modelnv;
  MatX eye_num_ps;

  MatX D; // entire differentiation matrix
  MatX D2; // entire differentiation matrix squared
  MatX D_ps;   // small part of the differentiation matrix
  MatX D2_ps;  // small part of the differentiation matrix squared

  Eigen::RowVectorXd kron_ones;

  MatX AGHF_jac_x;
  MatX AGHF_jac_xd;
  MatX AGHF_jac_xdd;
  MatX temp_mat;

  MatX jac_aps;
  MatX jac_daps;
  MatX jac_ddaps;

  /**
   * @brief Constructor for double integrator and spiral system.
   * @param[in] k_val Penalty parameter.
   * @param[in] N_val Number of bodies in the system
   */
  AghfPybindWrapper(
      double k_val,
      int N_val);  // constructor for double integrator and spiral system

  // Constructor for the AGHF where the lagrangian has been augmented with
  // inequality constraints that utilize an activation function \sum_i k_cons *
  // g_i(x)^2 * S (g_i(x))

  /**
   * @brief Constructor with URDF model, tuning parameter, and matrices.
   * @param[in] urdf_filename Path to the URDF file.
   * @param[in] k_val  Penalty parameter.
   * @param[in] j_type_val Joint type values.
   * @param[in] D_val Full Pseudospectral First derivative matrix.
   * @param[in] D2_val Full Pseudospectral Second derivative matrix.
   * @param[in] scaling_val Scaling factor.
   * @param[in] fixed_end_joint_force_mode Flag to determine whether you want to
   * compute the forces at the fixed end joint of a kinematic chain. (Needed to
   * compute the forces at the end effector of a kinematic chain like done in
   * the Waiter problem)
   * @param[in] use_jacobian true for analytical jacobian, false for numerical jacobian
   */
  AghfPybindWrapper(const std::string& urdf_filename,
                    double k_val,
                    const Eigen::Ref<VecX> j_type_val,
                    Eigen::Ref<MatX> D_val,
                    Eigen::Ref<MatX> D2_val,
                    double scaling_val=1,
                    int fixed_end_joint_force_mode=0,
                    bool use_jacobian=true);

  /**
   * @brief Multiplies a 3D tensor with a 2D matrix.
   * @details This function does 3D tensor - Matrix mulitplication in the
   * following way: Given tensor3D of dims (I,J,K)  and mat2D of dims (J,L) it
   * multiplies them based on tensor_mult_dim and matrix_mult_dim. e.g if
   * tensor_mult_dim = 1 and matrix_mult_dim = 0 then the multiplication of
   * tensor3D x mat2D will yield an Outputtensor3D of dims (I,L,K) where each
   * individual matrix multiplication would be of the form
   * tensor3D(:,:,idx)*mat2D which is (I,J) * (J,L) multiplication
   * @param[in] mat2D 2D matrix input.
   * @param[in] tensor3D 3D tensor input.
   * @param[in] tensor_mult_dim Tensor multiplication dimension.
   * @param[in] matrix_mult_dim Matrix multiplication dimension.
   * @return Resulting 3D tensor.
   */
  Eigen::Tensor<double, 3> TensorMatrixMult_3Dwith2D(
      Eigen::Ref<MatX> mat2D,
      Eigen::Tensor<double, 3>& tensor3D,
      int tensor_mult_dim,
      int matrix_mult_dim);

  /**
   * @brief Multiplies a 2D matrix with a 3D tensor.
   * @details This function does Matrix - 3D tensor mulitplication in the
   * following way: Given mat2D of dims (I,J)  and tensor3D of dims (J,K,L) it
   * multiplies them based on tensor_mult_dim and matrix_mult_dim. e.g if
   * tensor_mult_dim = 0 and  matrix_mult_dim = 1 then the multiplication of
   * mat2D x tensor3D will yield an output tensor3D of dims (I,K,L) where each
   * individual matrix multiplication would be of the form mat2D *
   * tensor3D(:,:,idx) which is (I,J) * (J,K) multiplication
   * @param[in] mat2D 2D matrix input.
   * @param[in] tensor3D 3D tensor input.
   * @param[in] tensor_mult_dim Tensor multiplication dimension.
   * @param[in] matrix_mult_dim Matrix multiplication dimension.
   * @return Resulting 3D tensor.
   */
  Eigen::Tensor<double, 3> TensorMatrixMult_2Dwith3D(
      Eigen::Ref<MatX> mat2D,
      Eigen::Tensor<double, 3>& tensor3D,
      int tensor_mult_dim,
      int matrix_mult_dim);

  /**
   * @brief Multiplies a 3D tensor with a 1D vector.
   * @details This function does 3D tensor - Vector mulitplication and returns a
   * matrix in the following way: Given tensor3D of dims (I,J,K)  and vec1D of
   * dims (J) it multiplies them based on tensor_mult_dim and the only dimension
   * in the vector. e.g if tensor_mult_dim = 1 then the multiplication of
   * tensor3D x vec1D will yield an OutputTensor2D of dims (I,K) where each
   * individual matrix-vector multiplication would be of the form
   * tensor3D(:,:,idx)*vec1D which is (I,J) * (J) multiplication
   * @param[in] vec1D 1D vector input.
   * @param[in] tensor3D 3D tensor input.
   * @param[in] tensor_mult_dim Tensor multiplication dimension.
   * @return Resulting 2D matrix.
   */
  Eigen::MatrixXd TensorVectorMult_3Dwith1D(Eigen::Ref<VecX> vec1D,
                                            Eigen::Tensor<double, 3>& tensor3D,
                                            int tensor_mult_dim);

  /**
   * @brief Sets obstacle information.
   * @param[in] obstaclesInfo_inp Obstacle data.
   * @param[in] tau Parameter controlling obstacle influence.
   */
  void set_obstacles(const py::array_t<double> obstaclesInfo_inp,
                     const double tau);

  /**
   * @brief Sets the obstacle avoidance constraints for the optimization
   * problem.
   * @param[in] obstaclesInfo_inp Obstacle data.
   * @param[in] c_cons_inp Activation function sharpness parameter.
   * @param[in] k_cons_inp Constraint Penalty parameter.
   */
  void set_activated_obstacles(const py::array_t<double> obstaclesInfo_inp,
                               const double c_cons_inp,
                               const double k_cons_inp);

    /*
    * @brief Set the obstacle avoidance penalty for box objects.
    * @param[in] 
    * @param[in] 
    * @param[in] 
    * @param[in] 
    */
    void set_activated_box_obstacles(
        const std::vector<Vec3>& box_center_mat_inp,
        const std::vector<Vec3>& box_orientation_mat_inp,
        const std::vector<Vec3>& box_size_inp,
        const std::vector<double>& joint_sphere_radius_vec_inp,
        const double c_cons_inp,
        const double k_cons_inp);

  /**
   * @brief Sets state limits.
   * @param[in] stateLimitsLower_inp Lower state limits.
   * @param[in] stateLimitsUpper_inp Upper state limits.
   * @param[in] tau Parameter controlling how fast the barrier enforcing the
   * state limits goes to infinity as you approach the limit.
   */
  void set_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                        const Eigen::Ref<VecX> stateLimitsUpper_inp,
                        const double tau);

  /**
   * @brief Sets the state limit constraints for the optimization.
   * @param[in] stateLimitsLower_inp Lower state limits.
   * @param[in] stateLimitsUpper_inp Upper state limits.
   * @param[in] c_cons_inp Activation function sharpness parameter.
   * @param[in] k_cons_inp Constraint Penalty parameter.
   */

  void set_activated_state_limits(const Eigen::Ref<VecX> stateLimitsLower_inp,
                                  const Eigen::Ref<VecX> stateLimitsUpper_inp,
                                  const double c_cons_inp,
                                  const double k_cons_inp);

  /**
   * @brief Sets the input limit constraints for the optimization.
   * @param[in] inputLimitsLower_inp Lower input limits.
   * @param[in] inputLimitsUpper_inp Upper input limits.
   * @param[in] c_cons_inp Activation function sharpness parameter.
   * @param[in] k_cons_inp Constraint Penalty parameter.
   */

  void set_activated_input_limits(const Eigen::Ref<VecX> inputLimitsLower_inp,
                                  const Eigen::Ref<VecX> inputLimitsUpper_inp,
                                  const double c_cons_inp,
                                  const double k_cons_inp);

  void set_activated_input_limits_ALM(
    const Eigen::Ref<VecX> inputLimitsLower_inp,
    const Eigen::Ref<VecX> inputLimitsUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp
  );



  

  

  void set_activated_obstacles_ALM(
  const py::array_t<double> obstaclesInfo_inp,
  const double c_cons_inp,
  const double k_cons_inp
);
void set_activated_state_limits_ALM(const Eigen::Ref<VecX> stateLimitsLower_inp,
    const Eigen::Ref<VecX> stateLimitsUpper_inp,
    const double c_cons_inp,
    const double k_cons_inp);

void compute_ALM_penalty_terms(
        const VecX& x, const VecX& xd, const VecX& xdd, const VecX& mu,
        VecX& d_penalty_dx, VecX& d_dt_d_penalty_dxd);
    
  VecX compute_ALM_multiplier_rhs(
        const VecX& x, const VecX& xd, const VecX& mu);

  void set_q_trajectory_penalty(const Eigen::Ref<MatX> q_traj_inp,
                                int num_samples,
                                double k_cons_inp);

  /**
   * @brief Sets input limit constraints on the endpoint nodes
   * @param[in] inputLimitsLower_inp Lower input limits.
   * @param[in] inputLimitsUpper_inp Upper input limits.
   * @param[in] c_cons_inp Activation function sharpness parameter.
   * @param[in] k_cons_inp Constraint Penalty parameter.
   */

  void set_activated_input_limits_endpoint(const Eigen::Ref<VecX> inputLimitsEndpointLower_inp,
                                           const Eigen::Ref<VecX> inputLimitsEndpointUpper_inp,
                                           const double c_cons_inp,
                                           const double k_cons_inp);

                                           /**
   * @brief Sets acceleration limit constraints on the endpoint nodes
   * @param[in] accelLimitsLower_inp Lower input limits.
   * @param[in] accelLimitsUpper_inp Upper input limits.
   * @param[in] c_cons_inp Activation function sharpness parameter.
   * @param[in] k_cons_inp Constraint Penalty parameter.
   */

  void set_activated_accel_limits_endpoint(const Eigen::Ref<VecX> accelLimitsEndpointLower_inp,
                                           const Eigen::Ref<VecX> accelLimitsEndpointUpper_inp,
                                           const double c_cons_inp,
                                           const double k_cons_inp);

  /**
   * @brief Computes and updates the values of the mass matrix H and its
   * derivative H_dot using the chain rule in the Composite
   * Rigid Body Algorithm (CRBA).
   * @param[in] xp1 First N states (joint angles).
   * @param[in] xp2 Second N states (joint veclocities).
   * @note updates the variables H and H_dot
   */

  void CRBA_D(const Eigen::Ref<VecX> xp1, const Eigen::Ref<VecX> xp2);

  /**
   * @brief Computes partial derivatives of H using chain rule in the Composite
   * Rigid Body Algorithm (CRBA).
   * @param[in] xp1 First N states (joint angles).
   * @param[in] xp2 Second N states (joint veclocities).
   * @param[out] H Mass matrix.
   * @param[out] H_dot Time derivative of Mass Matrix.
   * @param[out] dH_dq Tensor of first partial derivatives of the Mass Matrix.
   * @param[out] ddH_ddq Tensor of second partial derivatives of the Mass
   * Matrix.
   */
  void CRBA_2D(const Eigen::Ref<VecX> xp1,
               const Eigen::Ref<VecX> xp2,
               Eigen::Ref<MatX> H,
               Eigen::Ref<MatX> H_dot,
               Eigen::Tensor<double, 3>& dH_dq,
               Eigen::Tensor<double, 4>& ddH_ddq);

  /**
   * @brief Computes second derivatives of the Forward Dynamics using ABA based
   * on https://arxiv.org/abs/2302.06001
   * @param[in] dFD_dq Partial derivative of Forward Dynamics wrt joint angles.
   * @param[in] dFD_dv Partial derivative of Forward Dynamics wrt joint
   * velocities.
   * @param[in] H_inv Inverse of Mass matrix.
   * @param[in] ddID_ddq Tensor of second partial derivates of Inverse Dynamics
   * wrt joint angles.
   * @param[in] ddID_ddv Tensor of second partial derivates of Inverse Dynamics
   * wrt joint velocities.
   * @param[in] ddID_dqdv Tensor of Mixed partial derivatives of Inverse
   * Dynamics wrt joint angles and joint velocities.
   * @param[in] ddID_dadq Tensor of Mixed partial derivatives of Inverse
   * Dynamics wrt joint acceleration and joint angles.
   * @param[out] ddFD_ddq Tensor of second partial derivatives of Forward
   * Dynamics wrt joint angles.
   * @param[out] ddFD_ddv Tensor of second partials derivatives of Forward
   * Dynamics wrt joint velocities.
   * @param[out] ddFD_dqdv Mixed partial derivatives of Forward Dynamics wrt
   * joint angles and joint velocities.
   * @param[out] ddFD_dudq Mixed partial derivatives of Forward Dynamics wrt
   * joint torques and joint angles.
   */
  void ABA_2D(Eigen::Ref<MatX> dFD_dq,
              Eigen::Ref<MatX> dFD_dv,
              Eigen::Ref<MatX> H_inv,
              Eigen::Tensor<double, 3>& ddID_ddq,
              Eigen::Tensor<double, 3>& ddID_ddv,
              Eigen::Tensor<double, 3>& ddID_dqdv,
              Eigen::Tensor<double, 3>& ddID_dadq,
              Eigen::Tensor<double, 3>& ddFD_ddq,
              Eigen::Tensor<double, 3>& ddFD_ddv,
              Eigen::Tensor<double, 3>& ddFD_dqdv,
              Eigen::Tensor<double, 3>& ddFD_dudq);

  /**
   * @brief Computes HTH terms and their derivatives.
   * @param[in] H Mass matrix.
   * @param[in] H_inv Inverse of the mass matrix.
   * @param[out] dHinv_dq Tensor of partial derivatives of the inverse mass
   * matrix w.r.t joint angles.
   * @param[out] HTH Product of H^T and H.
   * @param[out] HinvTHinv Product of H_inv^T and H_inv.
   * @param[out] HinvTHinv_dxp1 Tensor of partial derivatives of HinvTHinv w.r.t
   * the first N states.
   */
  void get_HTH_terms(Eigen::Ref<MatX> H,
                     Eigen::Ref<MatX> H_inv,
                     Eigen::Tensor<double, 3>& dHinv_dq,
                     Eigen::Ref<MatX> HTH,
                     Eigen::Ref<MatX> HinvTHinv,
                     Eigen::Tensor<double, 3>& HinvTHinv_dxp1);

  /**
   * @brief Computes partial derivative of the time derivative
   * of the Mass Matrix wrt joint positions and also returns product of ddH_ddq
   * * (xp2 - FD_0)
   * @param[in] xdp1 Vector of the derivative of the first N states.
   * @param[in] ddH_ddq Tensor of second partial derivatives of the Mass Matrix.
   * @param[in] xdp2_p_FD Vector of the derivative of the second N states minus
   * the acceleration FD_0
   * @param[in] contract_dims An array containing a pair of indices defining
   * which dimensions to do the tensor matrix multiplication along
   * @param[out] dHdot_dq Tensor of partial derivatives of the time derivative
   * of the Mass Matrix w.r.t the first N states.
   * @param[out] ddH_ddxp1_xdp2_p_FD Tensor constaining the 4D_tensor-matrix
   * multiplication: ddH_ddq * (xp2 - FD_0).
   */

  void get_Hdot_D(Eigen::Ref<VecX> xdp1,
                  Eigen::Tensor<double, 4>& ddH_ddq,
                  Eigen::Ref<VecX> xdp2_p_FD,
                  Eigen::array<Eigen::IndexPair<int>, 1>& contract_dims,
                  Eigen::Tensor<double, 3>& dHdot_dq,
                  Eigen::Tensor<double, 3>& ddH_ddxp1_xdp2_p_FD);

  /**
   * @brief Computes partial derivatives of the time derivative
   * of the grouped Coriolis and gravity term (C)
   * @param[in] xdp1 Vector of the derivative of the first N states.
   * @param[in] xdp2 Vector of the derivative of the second N states.
   * @param[in] ddC_ddq Tensor of second partial derivatives of the grouped
   * Coriolis and gravity term (C) wrt joint angles.
   * @param[in] ddC_ddv Tensor of second partial derivatives of the grouped
   * Coriolis and gravity term (C) wrt joint velocities.
   * @param[in] ddC_dqdv  Tensor of partial derivatives of the grouped
   * Coriolis and gravity term (C) wrt joint angles and joint
   * velocities.
   * @param[in] ddC_dvdq  Tensor of partial derivatives of the grouped
   * Coriolis and gravity term (C) wrt joint velocities and joint
   * angles.
   * @param[out] dCdot_dxp1 Partial derivative of the time derivative
   * of the grouped Coriolis and gravity term (C) w.r.t the first N states.
   * @param[out] dCdot_dxp2 Partial derivative of the time derivative
   * of the grouped Coriolis and gravity term (C) w.r.t the second N states.
   */

  void get_Cdot_D(Eigen::Ref<VecX> xdp1,
                  Eigen::Ref<VecX> xdp2,
                  Eigen::Tensor<double, 3>& ddC_ddq,
                  Eigen::Tensor<double, 3>& ddC_ddv,
                  Eigen::Tensor<double, 3>& ddC_dqdv,
                  Eigen::Tensor<double, 3>& ddC_dvdq,
                  Eigen::Ref<MatX> dCdot_dxp1,
                  Eigen::Ref<MatX> dCdot_dxp2);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points. This function is for debugging when comparing
   * timescaled version with factor one and unscaled version.
   * @param[in] x 2N vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void compute_AGHF_RHS_no_timescaling(const Eigen::Ref<MatX> x,
                        const Eigen::Ref<MatX> xd,
                        const Eigen::Ref<MatX> xdd,
                        const int num_samples,
                        const Eigen::Ref<MatX> x0_x0d_x0dd,
                        const Eigen::Ref<MatX> xf_xfd_xfdd,
                        Eigen::Ref<MatX> AGHF_RHS);

  /**
   * @brief Computes the Jacobian of the right-hand side (RHS) of the AGHF at
   * all the pseudospectral nodes to pass to the ODE solver. This function is
   * for debugging when comparing timescaled version with factor one and
   * unscaled version.
   * @param[in] x 2N vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the AGHF RHS
   * @param[out] AGHF_jac Matrix storing the Jacobian of RHS of the AGHF at all
   * the pseudospectral nodes to be passed to the ODE solver, with dimensions
   * (2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes).
   */
  void compute_PSAGHF_jac_no_timescaling(const Eigen::Ref<MatX> x,
                          const Eigen::Ref<MatX> xd,
                          const Eigen::Ref<MatX> xdd,
                          const int num_samples,
                          const Eigen::Ref<MatX> x0_x0d_x0dd,
                          const Eigen::Ref<MatX> xf_xfd_xfdd,
                          Eigen::Ref<MatX> AGHF_jac);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points
   * @param[in] x 2N vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void compute_AGHF_RHS(const Eigen::Ref<MatX> x,
                        const Eigen::Ref<MatX> xd,
                        const Eigen::Ref<MatX> xdd,
                        const int num_samples,
                        const Eigen::Ref<MatX> x0_x0d_x0dd,
                        const Eigen::Ref<MatX> xf_xfd_xfdd,
                        Eigen::Ref<MatX> AGHF_RHS);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points during phase 1
   * @param[in] x 2N vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void set_n_interpolation(size_t n_interp);
  
  VecX what_ceq(const VecX& x, 
    const VecX& xd, 
    const VecX& mu);

    
  void compute_AGHF_RHS_ALM(
    const Eigen::Ref<MatX> x, // [num_tests × 4] states, for double pendu
    const Eigen::Ref<MatX> xd, //state derivatives 
    const Eigen::Ref<MatX> xdd, // state second derivatives
    const Eigen::Ref<MatX> mu, // multipliers
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS_x, //old output
    Eigen::Ref<MatX> AGHF_RHS_mu //throw out mu rhs as well
  );
void compute_AGHF_RHS_ALM_PHASE1(
    const Eigen::Ref<MatX> x,
    const Eigen::Ref<MatX> xd,
    const Eigen::Ref<MatX> xdd,
    const Eigen::Ref<MatX> mu,
    const int num_samples,
    const Eigen::Ref<MatX> x0_x0d_x0dd,
    const Eigen::Ref<MatX> xf_xfd_xfdd,
    Eigen::Ref<MatX> AGHF_RHS_x,
    Eigen::Ref<MatX> AGHF_RHS_mu);
void compute_AGHF_RHS_ALM_Interpolation(
      const Eigen::Ref<MatX> x,
      const Eigen::Ref<MatX> xd,
      const Eigen::Ref<MatX> xdd,
      const Eigen::Ref<MatX> mu_interp,
      const int num_samples,
      const Eigen::Ref<MatX> x0_x0d_x0dd,
      const Eigen::Ref<MatX> xf_xfd_xfdd,
      Eigen::Ref<MatX> AGHF_RHS_x,
      Eigen::Ref<MatX> AGHF_RHS_mu_interp);

  void compute_AGHF_RHS_PHASE1(const Eigen::Ref<MatX> x,
                                const Eigen::Ref<MatX> xd,
                                const Eigen::Ref<MatX> xdd,
                                const int num_samples,
                                const Eigen::Ref<MatX> x0_x0d_x0dd,
                                const Eigen::Ref<MatX> xf_xfd_xfdd,
                                Eigen::Ref<MatX> AGHF_RHS);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points during phase 1
   * @param[in] x 2N vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void compute_AGHF_RHS_PHASE1_no_timescaling(const Eigen::Ref<MatX> x,
                                         const Eigen::Ref<MatX> xd,
                                         const Eigen::Ref<MatX> xdd,
                                         const int num_samples,
                                         const Eigen::Ref<MatX> x0_x0d_x0dd,
                                         const Eigen::Ref<MatX> xf_xfd_xfdd,
                                         Eigen::Ref<MatX> AGHF_RHS);
  
  void compute_PSAGHF_jac_PHASE1(const Eigen::Ref<MatX> x,
                                         const Eigen::Ref<MatX> xd,
                                         const Eigen::Ref<MatX> xdd,
                                         const int num_samples,
                                         const Eigen::Ref<MatX> x0_x0d_x0dd,
                                         const Eigen::Ref<MatX> xf_xfd_xfdd,
                                         Eigen::Ref<MatX> AGHF_jac);
  /**
   * @brief Computes the Jacobian of the right-hand side (RHS) of the AGHF at
   * all the pseudospectral nodes to pass to the ODE solver
   * @param[in] x 2N vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the AGHF RHS
   * @param[out] AGHF_jac Matrix storing the Jacobian of RHS of the AGHF at all
   * the pseudospectral nodes to be passed to the ODE solver, with dimensions
   * (2*model.nv*num_ps_nodes, 2*model.nv*num_ps_nodes).
   */
  void compute_PSAGHF_jac(const Eigen::Ref<MatX> x,
                          const Eigen::Ref<MatX> xd,
                          const Eigen::Ref<MatX> xdd,
                          const int num_samples,
                          const Eigen::Ref<MatX> x0_x0d_x0dd,
                          const Eigen::Ref<MatX> xf_xfd_xfdd,
                          Eigen::Ref<MatX> AGHF_jac);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points for the double integrator system
   * @param[in] x  Vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void compute_AGHF_RHS_doubleint(const Eigen::Ref<MatX> x,
                                  const Eigen::Ref<MatX> xd,
                                  const Eigen::Ref<MatX> xdd,
                                  const int num_samples,
                                  Eigen::Ref<MatX> AGHF_RHS);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points for the double integrator system with constraints on the
   * velocity
   * @param[in] x  Vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void compute_AGHF_RHS_doubleint_vel_cons(const Eigen::Ref<MatX> x,
                                           const Eigen::Ref<MatX> xd,
                                           const Eigen::Ref<MatX> xdd,
                                           const int num_samples,
                                           Eigen::Ref<MatX> AGHF_RHS);

  /**
   * @brief Computes the right-hand side (RHS) of the AGHF at num_samples
   * trajectory points for a linear system with dynamics that cause it to move
   * in a spiral
   * @param[in] x  Vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[in] xdd Second derivatives of the states.
   * @param[in] num_samples Number of trajectory points to evaluate the  at.
   * @param[out] AGHF_RHS Matrix storing the RHS of the AGHF, with dimensions
   * (num_samples, 2 * N).
   */
  void compute_AGHF_RHS_spiral(const Eigen::Ref<MatX> x,
                               const Eigen::Ref<MatX> xd,
                               const Eigen::Ref<MatX> xdd,
                               const int num_samples,
                               Eigen::Ref<MatX> AGHF_RHS);

  /**
   * @brief Check if the specified state violate any state limit constraints or
   * obstacles
   * @param[in] x  Vector of states.
   * @param[in] xd First derivatives of the states.
   * @param[out] flag If the state satisfy all constraints, the flag will
   * evaluate to true. Else false.
   * @param[out] g_value_for_sphere_obs This function will update the vector
   * when obstacles exists. g_value_for_sphere_obs would be 3 dimemsional: the
   * first dimension correspond to node index; the second dimension correspond
   * to joint index; the third dimension correspond to obstacle index;
   * @param[out] g_value_for_upper_and_lower This function will update the
   * vector when state limits are specified. g_value_for_upper_and_lower would
   * be 3 dimemsional: the first dimension correspond to node index; the second
   * dimension correspond to state index; for the third dimension, the first
   * column correspond to the g_value for upper limit, the second column
   * correspond to the g_value for lower limit;
   */
  bool constraints_checker(const Eigen::Ref<MatX>& x,
                           const Eigen::Ref<MatX>& xd);

  bool constraints_checker_beta(const Eigen::Ref<MatX>& q,
                                const Eigen::Ref<MatX>& qd,
                                const Eigen::Ref<MatX>& u,
                                const Eigen::Ref<MatX>& qdd);

  /**
   * @brief return g_value_for_sphere_obs as a list of np.matrix in python.
   * This function serve as an interface to enable python to have access to the
   *vector.
   * @param[out] g_value_for_sphere_obs This function will update the vector
   *when obstacles exists. g_value_for_sphere_obs would be 3 dimemsional: the
   *first dimension correspond to node index; the second dimension correspond to
   *joint index; the third dimension correspond to obstacle index;
   **/
  std::vector<MatX> get_g_value_for_sphere_obs();

  /**
   * @brief return g_value_for_upper_and_lower as a list of np.matrix in python.
   * This function serve as an interface to enable python to have access to the
   * vector.
   * @param[out] g_value_for_upper_and_lower This function will update the
   * vector when state limits are specified. g_value_for_upper_and_lower would
   * be 3 dimemsional: the first dimension correspond to node index; the second
   * dimension correspond to state index; for the third dimension, the first
   * column correspond to the g_value for upper limit, the second column
   * correspond to the g_value for lower limit;
   */
  std::vector<MatX> get_g_value_for_upper_and_lower();

  std::vector<MatX> get_g_value_for_input_upper_and_lower();

  std::vector<MatX> get_g_value_for_box_obs();

  std::vector<MatX> get_g_value_for_input_endpoint_upper_and_lower();

  std::tuple<double, double, double> update_L_with_barrier(const Eigen::Ref<VecX> &x, const Eigen::Ref<VecX> &xd, bool compute_endpoint_penalty);
  std::tuple<double, double, double> update_L_with_ALM(const Eigen::Ref<VecX> &x,
    const Eigen::Ref<VecX> &xd,
    const Eigen::Ref<VecX> &mu,
    bool compute_endpoint_penalty);
    std::tuple<double, double, double> update_L_with_ALM_phase1(const Eigen::Ref<VecX> &x,
    const Eigen::Ref<VecX> &xd,
    const Eigen::Ref<VecX> &mu,
    bool compute_endpoint_penalty);

};

#endif  // PYBIND_WRAPPER_HPP