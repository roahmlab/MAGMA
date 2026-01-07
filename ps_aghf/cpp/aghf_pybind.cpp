#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <Eigen/Dense>

#include "PybindWrapper.h"

namespace py = pybind11;

PYBIND11_MODULE(aghf_pybind, m)
{
  m.doc() = "pybind11 aghf_pybind plugin";

  py::class_<AghfPybindWrapper>(m, "AghfPybindWrapper")
      .def(py::init<double, int>())
      .def(py::init<const std::string&, double, Eigen::Ref<Eigen::VectorXd>,
                      Eigen::Ref<Eigen::MatrixXd>, Eigen::Ref<Eigen::MatrixXd>, double, int, bool>(),
             py::arg("urdf_filename"),
             py::arg("k_val"),
             py::arg("j_type_val"),
             py::arg("D_val"),
             py::arg("D2_val"),
             py::arg("scaling_val") = 1,
             py::arg("fixed_end_joint_force_mode") = 0,
             py::arg("use_jacobian") = true)
      .def("set_obstacles", &AghfPybindWrapper::set_obstacles)
      .def("set_state_limits", &AghfPybindWrapper::set_state_limits)
      .def("CRBA_D", &AghfPybindWrapper::CRBA_D)
      .def("CRBA_2D", &AghfPybindWrapper::CRBA_2D)
      .def("compute_PSAGHF_jac_PHASE1",
           &AghfPybindWrapper::compute_PSAGHF_jac_PHASE1)
      .def("compute_PSAGHF_jac", &AghfPybindWrapper::compute_PSAGHF_jac)
      .def("compute_PSAGHF_jac_no_timescaling",
           &AghfPybindWrapper::compute_PSAGHF_jac_no_timescaling)
      .def("compute_AGHF_RHS_doubleint",
           &AghfPybindWrapper::compute_AGHF_RHS_doubleint)
      .def("compute_AGHF_RHS_spiral",
           &AghfPybindWrapper::compute_AGHF_RHS_spiral)
      .def("compute_AGHF_RHS_doubleint_vel_cons",
           &AghfPybindWrapper::compute_AGHF_RHS_doubleint_vel_cons)
      .def("compute_AGHF_RHS", &AghfPybindWrapper::compute_AGHF_RHS)
      .def("compute_AGHF_RHS_PHASE1",
           &AghfPybindWrapper::compute_AGHF_RHS_PHASE1)
     .def("compute_AGHF_RHS_ALM_PHASE1",
           &AghfPybindWrapper::compute_AGHF_RHS_ALM_PHASE1)
      .def("compute_AGHF_RHS_PHASE1_no_timescaling",
           &AghfPybindWrapper::compute_AGHF_RHS_PHASE1_no_timescaling)
      .def("compute_AGHF_RHS_no_timescaling",
           &AghfPybindWrapper::compute_AGHF_RHS_no_timescaling)
      .def("set_activated_state_limits",
           &AghfPybindWrapper::set_activated_state_limits)
      .def("set_activated_input_limits",
           &AghfPybindWrapper::set_activated_input_limits)
      .def("set_activated_input_limits_endpoint",
           &AghfPybindWrapper::set_activated_input_limits_endpoint)
     .def("set_activated_accel_limits_endpoint",
           &AghfPybindWrapper::set_activated_accel_limits_endpoint)
      .def("set_activated_obstacles",
           &AghfPybindWrapper::set_activated_obstacles)
      .def("set_q_trajectory_penalty",
           &AghfPybindWrapper::set_q_trajectory_penalty)
      .def("constraints_checker", &AghfPybindWrapper::constraints_checker)
      .def("constraints_checker_beta",
           &AghfPybindWrapper::constraints_checker_beta)
      .def("get_g_value_for_sphere_obs",
           &AghfPybindWrapper::get_g_value_for_sphere_obs)
      .def("get_g_value_for_upper_and_lower",
           &AghfPybindWrapper::get_g_value_for_upper_and_lower)
      .def("get_g_value_for_input_upper_and_lower",
           &AghfPybindWrapper::get_g_value_for_input_upper_and_lower)
      .def("get_g_value_for_input_endpoint_upper_and_lower",
           &AghfPybindWrapper::get_g_value_for_input_endpoint_upper_and_lower)
     .def("set_activated_box_obstacles", 
          &AghfPybindWrapper::set_activated_box_obstacles)
     .def("set_activated_input_limits_ALM",
             &AghfPybindWrapper::set_activated_input_limits_ALM)
     .def("set_activated_obstacles_ALM", 
          &AghfPybindWrapper::set_activated_obstacles_ALM)
     .def("set_activated_state_limits_ALM", 
          &AghfPybindWrapper::set_activated_state_limits_ALM)
     .def("create_composite_ALM_constraints",
     &AghfPybindWrapper::create_composite_ALM_constraints)
     .def("add_input_constraints_to_composite",
     &AghfPybindWrapper::add_input_constraints_to_composite)
     .def("add_state_constraints_to_composite",
     &AghfPybindWrapper::add_state_constraints_to_composite)
     .def("add_dynamic_feasibility_constraints_to_composite",
     &AghfPybindWrapper::add_dynamic_feasibility_constraints_to_composite)
     .def("add_obstacle_constraints_to_composite",
     &AghfPybindWrapper::add_obstacle_constraints_to_composite)
     .def("get_constraint_violations", 
     &AghfPybindWrapper::get_constraint_violations)
     .def("add_box_constraints_to_composite",
     &AghfPybindWrapper::add_box_constraints_to_composite)
     .def("get_composite_constraint_count",
     &AghfPybindWrapper::get_composite_constraint_count)
     .def("compute_AGHF_RHS_ALM",
             &AghfPybindWrapper::compute_AGHF_RHS_ALM)
     .def("get_g_value_for_box_obs",
          &AghfPybindWrapper::get_g_value_for_box_obs)
     .def("update_L_with_barrier",
          &AghfPybindWrapper::update_L_with_barrier)
     .def("update_L_with_ALM",
          &AghfPybindWrapper::update_L_with_ALM)
     .def("update_L_with_ALM_phase1",
          &AghfPybindWrapper::update_L_with_ALM_phase1)
     .def("set_n_interpolation",
          &AghfPybindWrapper::set_n_interpolation)
     .def("compute_AGHF_RHS_ALM_Interpolation",
          &AghfPybindWrapper::compute_AGHF_RHS_ALM_Interpolation)
     .def("what_ceq",&AghfPybindWrapper::what_ceq);
     
}
