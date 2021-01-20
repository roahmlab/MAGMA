#ifndef PYBIND_WRAPPER_HPP
#define PYBIND_WRAPPER_HPP

#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>

#include <Eigen/Dense>

#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/bindings/python/parsers/urdf.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"

#include <iostream>
#include <fstream>
#include <chrono>

namespace py = pybind11;
namespace pino = pinocchio;

typedef Eigen::Matrix<double, 6, 6> Matrix6;
typedef Eigen::Matrix<double, 6, 1> Vector6;

class AghfPybindWrapper {
public:
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    pino::Model model;
    pino::Model model_fake;
    pino::Data data_real; // gravity is correct
    pino::Data data_fake; // gravity is incorrect: set to 0,0,0 to compute D_dot
    int NB;
    double k;
    Eigen::VectorXd j_type;
    
    Eigen::MatrixXd rnea_partial_dq_Ddot;
    Eigen::MatrixXd rnea_partial_dv_Ddot;
    Eigen::MatrixXd rnea_partial_da_Ddot;
    Eigen::MatrixXd D_dot;
    Eigen::VectorXd zero_vec;

    VecX q;
    VecX v;
    VecX xdp1;
    VecX acc;
    VecX xddp1;
    VecX xddp2;

    MatX dFD_dq;
    MatX dFD_dqd;
    MatX dFD_dtau;
    MatX dCbar_dq;
    VecX Cbar_dot;
    MatX dCbar_dv;
    MatX rnea_partial_da;
    MatX D;

    AghfPybindWrapper(const std::string& urdf_filename, int NB_val, double k_val, 
                      Eigen::Ref<VecX> j_type_val);
    
    void update_NM(Eigen::Ref<MatX> x, 
                   Eigen::Ref<MatX> xd, 
                   Eigen::Ref<MatX> xdd, 
                   const int num_samples,
                   Eigen::Ref<MatX> NM);
    // voud update_L()

    void update_D_dot(Eigen::Ref<VecX> q, Eigen::Ref<VecX> xdp1);
    void print_stuff(const MatX& mat, const std::string& name);
    
    void update_D_D_dot_BZ(Eigen::Ref<VecX> q, 
                         Eigen::Ref<VecX> xdp1); //untested
    void update_NM_BZ(Eigen::Ref<MatX> x, 
                      Eigen::Ref<MatX> xd, 
                      Eigen::Ref<MatX> xdd, 
                      const int num_samples,
                      Eigen::Ref<MatX> NM);

private:
    void jcalc(Matrix6& Xj, 
               Matrix6& dXjdt,
               Vector6& S, 
               const int jtype,
               const double q,
               const double q_d);
    Eigen::Matrix3d skew(const Eigen::Vector3d& v);

};

#endif // PYBIND_WRAPPER_HPP