// Bind the Humble MoveIt trajectory processor to the existing bus owner's timer.
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <cmath>
#include <list>
#include <memory>
#include <stdexcept>

namespace tp = trajectory_processing;
namespace py = pybind11;

PYBIND11_MODULE(toms_moveit_totg, m)
{
  py::class_<tp::Trajectory>(m, "Trajectory")
      .def(py::init([](const std::list<Eigen::VectorXd>& points, const Eigen::VectorXd& velocity,
                       const Eigen::VectorXd& acceleration, double tolerance) {
        if (points.size() < 2 || velocity.size() == 0 || acceleration.size() != velocity.size() ||
            !velocity.allFinite() || !acceleration.allFinite() || velocity.minCoeff() <= 0 ||
            acceleration.minCoeff() <= 0 || !std::isfinite(tolerance) || tolerance < 0)
          throw std::invalid_argument("invalid MoveIt trajectory limits");
        const Eigen::VectorXd* previous = nullptr;
        for (const auto& q : points) {
          if (q.size() != velocity.size() || !q.allFinite() || (previous && (q - *previous).norm() < 1e-10))
            throw std::invalid_argument("invalid or duplicate MoveIt waypoint");
          previous = &q;
        }
        auto plan = std::make_unique<tp::Trajectory>(tp::Path(points, tolerance), velocity, acceleration);
        if (!plan->isValid() || !std::isfinite(plan->getDuration()) || plan->getDuration() <= 0)
          throw std::invalid_argument("MoveIt time parameterization failed");
        return plan;
      }))
      .def_property_readonly("duration", &tp::Trajectory::getDuration)
      .def("position", &tp::Trajectory::getPosition)
      .def("velocity", &tp::Trajectory::getVelocity);
}
