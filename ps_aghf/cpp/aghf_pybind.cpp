#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <Eigen/Dense>
#include "PybindWrapper.h"

namespace py = pybind11;

PYBIND11_MODULE(aghf_pybind, m) {
    m.doc() = "pybind11 aghf_pybind plugin";

    py::class_<AghfPybindWrapper>(m, "AghfPybindWrapper")
        .def( py::init< const std::string&, double, Eigen::Ref<Eigen::VectorXd> >())
        .def( py::init<double, int >())
        .def( py::init<const std::string&, double, Eigen::Ref<Eigen::VectorXd>, Eigen::Ref<Eigen::MatrixXd>, Eigen::Ref<Eigen::MatrixXd>>())
        .def( "set_obstacles", &AghfPybindWrapper::set_obstacles)
        .def( "set_state_limits", &AghfPybindWrapper::set_state_limits)
        .def( "set_activated_input_limits", &AghfPybindWrapper::set_activated_input_limits)
        .def( "update_D_D_dot", &AghfPybindWrapper::update_D_D_dot)
        .def( "get_D_partials", &AghfPybindWrapper::get_D_partials)
        .def( "get_NMT_jac", &AghfPybindWrapper::get_NMT_jac)
        .def( "update_NMT", &AghfPybindWrapper::update_NMT )
        .def( "update_NMT_doubleint", &AghfPybindWrapper::update_NMT_doubleint)
        .def( "update_NMT_spiral", &AghfPybindWrapper::update_NMT_spiral)
        .def( "update_NMT_doubleint_vel_cons", &AghfPybindWrapper::update_NMT_doubleint_vel_cons)
        .def( "update_NMT_aug", &AghfPybindWrapper::update_NMT_aug )
        .def( "set_activated_state_limits", &AghfPybindWrapper::set_activated_state_limits)
        .def( "set_activated_obstacles", &AghfPybindWrapper::set_activated_obstacles);
        // .def( "update_L_barr", &AghfPybindWrapper::update_L_barr);
}