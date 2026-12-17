#include "dynamics_mpc_controller/common/pinocchio_utils.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ocs2_pinocchio_interface/urdf.h>
#include <pinocchio/multibody/model.hpp>
#include <urdf_parser/urdf_parser.h>

namespace dynamics_mpc_controller::pinocchio_utils
{

ocs2::PinocchioInterface createPinocchioInterface(
  const std::string& robotUrdfPath,
  const std::vector<std::string>& jointsToRemove,
  const std::vector<double>& rotorReflectedInertia)
{
  const auto urdf_tree = urdf::parseURDFFile(robotUrdfPath);
  if (!urdf_tree) {
    throw std::runtime_error("Failed to parse URDF: " + robotUrdfPath);
  }

  auto model = std::make_shared<urdf::ModelInterface>(*urdf_tree);
  for (auto& [joint_name, joint] : model->joints_) {
    const bool remove_joint =
      std::find(jointsToRemove.begin(), jointsToRemove.end(), joint_name) != jointsToRemove.end();
    if (remove_joint || joint->mimic) {
      joint->type = urdf::Joint::FIXED;
    }
  }

  ocs2::PinocchioInterface interface = ocs2::getPinocchioInterfaceFromUrdfModel(std::move(model));
  if (rotorReflectedInertia.empty()) {
    return interface;
  }

  auto pinocchio_model = interface.getModel();
  if (rotorReflectedInertia.size() != static_cast<std::size_t>(pinocchio_model.nv)) {
    throw std::invalid_argument(
      "model_settings.rotorReflectedInertia must contain " + std::to_string(pinocchio_model.nv) +
      " values, got " + std::to_string(rotorReflectedInertia.size()) + ".");
  }
  for (std::size_t i = 0; i < rotorReflectedInertia.size(); ++i) {
    if (!std::isfinite(rotorReflectedInertia[i]) || rotorReflectedInertia[i] < 0.0) {
      throw std::invalid_argument(
        "model_settings.rotorReflectedInertia must be finite and non-negative.");
    }
    pinocchio_model.armature(static_cast<Eigen::Index>(i)) = rotorReflectedInertia[i];
  }
  return ocs2::PinocchioInterface(pinocchio_model, interface.getUrdfModelPtr());
}

}  // namespace dynamics_mpc_controller::pinocchio_utils
