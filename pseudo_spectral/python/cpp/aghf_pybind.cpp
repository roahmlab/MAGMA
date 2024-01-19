#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <Eigen/Dense>
#include "PybindWrapper.h"

namespace py = pybind11;

PYBIND11_MODULE(aghf_pybind, m) {
    m.doc() = "pybind11 aghf_pybind plugin";

    py::class_<AghfPybindWrapper>(m, "AghfPybindWrapper")
        .def( py::init< const std::string&, int, double, Eigen::Ref<Eigen::VectorXd> >() )
        .def( "update_NM", &AghfPybindWrapper::update_NM)
        .def( "update_D_dot", &AghfPybindWrapper::update_D_dot)
        .def( "print_stuff", &AghfPybindWrapper::print_stuff )
        .def( "update_D_D_dot_BZ", &AghfPybindWrapper::update_D_D_dot_BZ)
        .def( "update_NM_BZ", &AghfPybindWrapper::update_NM_BZ );
}