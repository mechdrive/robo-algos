/// @file rfs_bindings.cpp
/// @brief pybind11 Python bindings exposing C++17 robotics core algorithms.

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "forward_kinematics.hpp"
#include "inverse_kinematics.hpp"
#include "kalman_filter_1d.hpp"
#include "pid.hpp"
#include "transforms_2d.hpp"

namespace py = pybind11;

PYBIND11_MODULE(_rfs_cpp, m) {
        m.doc() = "C++17 Robo-Algos bindings";

    // 2D Transforms
    m.def("rotation_matrix_2d", &rfs::kinematics::rotation_matrix_2d, py::arg("theta"));
    m.def("homogeneous_transform_2d", &rfs::kinematics::homogeneous_transform_2d,
          py::arg("theta"), py::arg("tx"), py::arg("ty"));
    m.def("inverse_transform_2d", &rfs::kinematics::inverse_transform_2d, py::arg("T"));
    m.def("compose_transforms", &rfs::kinematics::compose_transforms, py::arg("T1"), py::arg("T2"));

    // 2-DOF Kinematics
    py::class_<rfs::kinematics::Vec2>(m, "Vec2")
        .def_readonly("x", &rfs::kinematics::Vec2::x)
        .def_readonly("y", &rfs::kinematics::Vec2::y);

    py::class_<rfs::kinematics::ArmPoints>(m, "ArmPoints")
        .def_readonly("base", &rfs::kinematics::ArmPoints::base)
        .def_readonly("joint1", &rfs::kinematics::ArmPoints::joint1)
        .def_readonly("end_effector", &rfs::kinematics::ArmPoints::end_effector);

    m.def("forward_kinematics_2dof", &rfs::kinematics::forward_kinematics,
          py::arg("q1"), py::arg("q2"), py::arg("L1") = 1.0, py::arg("L2") = 1.0);

    py::class_<rfs::kinematics::JointAngles>(m, "JointAngles")
        .def_readonly("q1", &rfs::kinematics::JointAngles::q1)
        .def_readonly("q2", &rfs::kinematics::JointAngles::q2);

    py::class_<rfs::kinematics::IKSolution>(m, "IKSolution")
        .def_readonly("elbow_up", &rfs::kinematics::IKSolution::elbow_up)
        .def_readonly("elbow_down", &rfs::kinematics::IKSolution::elbow_down)
        .def_readonly("reachable", &rfs::kinematics::IKSolution::reachable);

    m.def("inverse_kinematics_2dof", &rfs::kinematics::inverse_kinematics,
          py::arg("x"), py::arg("y"), py::arg("L1") = 1.0, py::arg("L2") = 1.0);

    // PID Controller
    py::class_<rfs::control::PIDController>(m, "PIDController")
        .def(py::init<double, double, double, double, double, double, double>(),
             py::arg("Kp"), py::arg("Ki"), py::arg("Kd"), py::arg("dt"),
             py::arg("output_min") = -1e300,
             py::arg("output_max") = 1e300,
             py::arg("integral_max") = 1e300)
        .def("update", &rfs::control::PIDController::update,
             py::arg("setpoint"), py::arg("measurement"))
        .def("reset", &rfs::control::PIDController::reset);

    // 1D Kalman Filter
    py::class_<rfs::localization::KalmanFilter1D>(m, "KalmanFilter1D")
        .def(py::init<double, double, double, double, double, double, double>(),
             py::arg("x0") = 0.0, py::arg("p0") = 1.0, py::arg("q") = 0.05,
             py::arg("r") = 1.0, py::arg("a") = 1.0, py::arg("b") = 1.0, py::arg("c") = 1.0)
        .def("predict", &rfs::localization::KalmanFilter1D::predict, py::arg("u") = 0.0)
        .def("update", &rfs::localization::KalmanFilter1D::update, py::arg("z"))
        .def_property_readonly("state", &rfs::localization::KalmanFilter1D::state)
        .def_property_readonly("variance", &rfs::localization::KalmanFilter1D::variance);
}
