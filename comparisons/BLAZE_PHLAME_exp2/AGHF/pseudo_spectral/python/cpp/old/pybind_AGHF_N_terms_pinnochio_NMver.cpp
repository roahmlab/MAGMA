#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>

#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/bindings/python/parsers/urdf.hpp"

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/aba-derivatives.hpp"
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"

#include <Eigen/Dense>

namespace py = pybind11;
using namespace pinocchio;

#include <iostream>
#include <fstream>
#include <chrono>

// PINOCCHIO_MODEL_DIR is defined by the CMake but you can define your own directory here.
#ifndef PINOCCHIO_MODEL_DIR
    #define PINOCCHIO_MODEL_DIR "path_to_the_model_dir"
#endif


// const std::string urdf_filename
// pybind11::dict get_NM(const pinocchio::ModelTpl<double, 0, pinocchio::JointCollectionDefaultTpl> & robot_model, const py::array_t<double>& xp1, 
//     const py::array_t<double>& xp2, const py::array_t<double>& xdp1, 
//     const py::array_t<double>& xdp2)
pybind11::dict get_NM(const std::string& urdf_filename, const py::array_t<double>& xp1, 
    const py::array_t<double>& xp2, const py::array_t<double>& xdp1, 
    const py::array_t<double>& xdp2)
{

    pinocchio::Model robot_model;
    pinocchio::urdf::buildModel(urdf_filename, robot_model);
    // // Build a data related to robot_model
    Data data(robot_model);
    size_t num_samples = 0;

    // Not sure if the numpy arrays and getting recopied when passed to the functions
    // Ideally, I would like to avoid this copying.

    // The problem is xp1.size, xp1,.size, works if you change the type 
    // to Eigen::Map<const Eigen::VectorXd> in the next 4 lines
    auto q = Eigen::Map<const Eigen::MatrixXd>(xp1.data(), xp1.size());
    auto v = Eigen::Map<const Eigen::MatrixXd>(xp2.data(), xp2.size());
    auto dx_p1 = Eigen::Map<const Eigen::MatrixXd>(xdp1.data(), xdp1.size());
    auto acc = Eigen::Map<const Eigen::MatrixXd>(xdp2.data(), xdp2.size());

    // py::buffer_info buf_info_q = xp1.request();
    // py::buffer_info buf_info_v = xp2.request();
    // py::buffer_info buf_info_dx_p1 = xdp1.request();
    // py::buffer_info buf_info_acc = xdp2.request();

    // Eigen::Map<const Eigen::MatrixXd> q(reinterpret_cast<const double*>(buf_info_q.ptr),
    //                                      buf_info_q.shape[0], buf_info_q.shape[1]);
    
    // Eigen::Map<const Eigen::MatrixXd> v(reinterpret_cast<const double*>(buf_info_v.ptr),
    //                                      buf_info_v.shape[0], buf_info_v.shape[1]);

    // Eigen::Map<const Eigen::MatrixXd> dx_p1(reinterpret_cast<const double*>(buf_info_dx_p1.ptr),
    //                                      buf_info_dx_p1.shape[0], buf_info_dx_p1.shape[1]);

    // Eigen::Map<const Eigen::MatrixXd> acc(reinterpret_cast<const double*>(buf_info_acc.ptr),
    //                                      buf_info_acc.shape[0], buf_info_acc.shape[1]);

    num_samples = q.cols();

    // Allocate joint configuration as well as joint velocity and torque
    // Eigen::VectorXd q = randomConfiguration(robot_model);
    // Eigen::VectorXd v = Eigen::VectorXd::Zero(robot_model.nv);
    // Eigen::VectorXd xdp1 = Eigen::VectorXd::Zero(robot_model.nv);
    // Eigen::VectorXd acc = Eigen::VectorXd::Zero(robot_model.nv);

    // Allocate vector of zeros that is the state dimension size to be used for subsequent computations
    Eigen::VectorXd zeros_ = Eigen::VectorXd::Zero(robot_model.nv);

    // Allocate result container
    Eigen::MatrixXd djoint_acc_dq = Eigen::MatrixXd::Zero(robot_model.nv, robot_model.nv);
    Eigen::MatrixXd djoint_acc_dv = Eigen::MatrixXd::Zero(robot_model.nv, robot_model.nv);
    Eigen::MatrixXd djoint_acc_dtau = Eigen::MatrixXd::Zero(robot_model.nv, robot_model.nv);

    Eigen::MatrixXd dCbar_dq = Eigen::MatrixXd::Zero(robot_model.nv, robot_model.nv);
    Eigen::VectorXd Cbar_dot = Eigen::VectorXd::Zero(robot_model.nv);
    Eigen::MatrixXd dCbar_dv = Eigen::MatrixXd::Zero(robot_model.nv, robot_model.nv);
    Eigen::MatrixXd rnea_partial_da = Eigen::MatrixXd::Zero(robot_model.nv, robot_model.nv);

    for (size_t i = 0; i < num_samples; i++) 
    {
        ////// Compute FD derivatives
        // Computes the forward dynamics (ABA) derivatives for all the joints of the robot
        computeABADerivatives(robot_model, data, q, v, zeros_, djoint_acc_dq, djoint_acc_dv, djoint_acc_dtau);        

        ////// Compute big coriolis vector C_bar
        nonLinearEffects(robot_model,data,q,v);

        //Computing Cbar_dot
        //To compute dCbar_dq = dC/dq*qd + dg/dq
        computeRNEADerivatives(robot_model, data, q, v, zeros_, dCbar_dq, dCbar_dv,rnea_partial_da); 
        Cbar_dot = dCbar_dq*dx_p1 + dCbar_dv*acc;

    }

    // Create a Python dictionary to hold the results
    py::dict results;

    results["djoint_acc_dq"] = djoint_acc_dq;
    results["djoint_acc_dv"] = djoint_acc_dv;
    results["djoint_acc_dtau"] = djoint_acc_dtau;
    results["Cbar_dot"] = Cbar_dot;
    results["C_bar"] = data.nle;
    return results;
}

// Binding the code
PYBIND11_MODULE(aghf_interface, m) {
    m.doc() = "AGHF Interface Module";
    m.def("get_NM", &get_NM, "Get NM");
}


