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
    pino::Data data; 
    double k = 1;
    Eigen::VectorXd j_type;

    Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xtree;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> I;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> Xup;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dXupdt;
    Eigen::Array<Vector6, 1, Eigen::Dynamic> S;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> IC;
    Eigen::Array<Matrix6, 1, Eigen::Dynamic> dICdt;
    
    Eigen::VectorXd zero_vec;

    VecX q;
    VecX v;
    VecX xdp1;
    VecX xdp2;
    VecX xddp1;
    VecX xddp2;

    MatX k_diag;
    MatX k_inv_diag;

    VecX FD_bot;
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

    AghfPybindWrapper(const std::string& urdf_filename, 
                      double k_val, 
                      const Eigen::Ref<VecX> j_type_val);

    void print_stuff(const MatX& mat, const std::string& name);
    
    void update_D_D_dot(const Eigen::Ref<VecX> q, 
                        const Eigen::Ref<VecX> v); 

    void update_NMT(const Eigen::Ref<MatX> x, 
                    const Eigen::Ref<MatX> xd, 
                    const Eigen::Ref<MatX> xdd, 
                    const int num_samples,
                    Eigen::Ref<MatX> NMT);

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