#ifndef DYNAMICS_MPC_CONTROLLER__PINOCCHIO_UTILS_HPP_
#define DYNAMICS_MPC_CONTROLLER__PINOCCHIO_UTILS_HPP_

#include <string>
#include <vector>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

namespace dynamics_mpc_controller::pinocchio_utils
{

// rotorReflectedInertia: rotor inertia reflected to each joint [kg m^2], in the order of the Pinocchio model; empty =
// none. It goes into model.armature, which Pinocchio's RNEA, CRBA and ABA add on the joint diagonal.
ocs2::PinocchioInterface createPinocchioInterface(
  const std::string& robotUrdfPath,
  const std::vector<std::string>& jointsToRemove,
  const std::vector<double>& rotorReflectedInertia);

}  // namespace dynamics_mpc_controller::pinocchio_utils

#endif  // DYNAMICS_MPC_CONTROLLER__PINOCCHIO_UTILS_HPP_
