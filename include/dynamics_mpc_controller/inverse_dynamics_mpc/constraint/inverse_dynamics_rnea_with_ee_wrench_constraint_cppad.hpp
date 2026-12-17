#ifndef DYNAMICS_MPC_CONTROLLER__INVERSE_DYNAMICS_MPC__CONSTRAINT__INVERSE_DYNAMICS_RNEA_WITH_EE_WRENCH_CONSTRAINT_CPPAD_HPP_
#define DYNAMICS_MPC_CONTROLLER__INVERSE_DYNAMICS_MPC__CONSTRAINT__INVERSE_DYNAMICS_RNEA_WITH_EE_WRENCH_CONSTRAINT_CPPAD_HPP_

#include <cstddef>
#include <string>

#include <ocs2_core/constraint/StateInputConstraintCppAd.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <pinocchio/multibody/fwd.hpp>

#include "dynamics_mpc_controller/common/joint_friction.hpp"

namespace dynamics_mpc_controller
{

class InverseDynamicsRneaWithEeWrenchConstraintCppAd final
  : public ocs2::StateInputConstraintCppAd
{
public:
  InverseDynamicsRneaWithEeWrenchConstraintCppAd(
    const ocs2::PinocchioInterface& pinocchioInterface,
    pinocchio::FrameIndex endEffectorFrameId,
    std::size_t jointDim,
    const JointFriction& jointFriction,
    const std::string& modelName,
    const std::string& modelFolder = "/tmp/ocs2",
    bool recompileLibraries = true,
    bool verbose = true);

  ~InverseDynamicsRneaWithEeWrenchConstraintCppAd() override = default;

  InverseDynamicsRneaWithEeWrenchConstraintCppAd* clone() const override
  {
    return new InverseDynamicsRneaWithEeWrenchConstraintCppAd(*this);
  }

  std::size_t getNumConstraints(ocs2::scalar_t time) const override;
  ocs2::vector_t getParameters(ocs2::scalar_t, const ocs2::PreComputation&) const override
  {
    return friction_parameters_;
  }

private:
  InverseDynamicsRneaWithEeWrenchConstraintCppAd(
    const InverseDynamicsRneaWithEeWrenchConstraintCppAd& rhs);

  ocs2::ad_vector_t constraintFunction(
    ocs2::ad_scalar_t time,
    const ocs2::ad_vector_t& state,
    const ocs2::ad_vector_t& input,
    const ocs2::ad_vector_t& parameters) const override;

  ocs2::PinocchioInterfaceCppAd pinocchio_interface_cpp_ad_;
  pinocchio::FrameIndex end_effector_frame_id_{0};
  std::size_t joint_dim_{0};
  ocs2::vector_t friction_parameters_;  // JointFriction::getParameters(); empty without friction
  bool friction_load_dependent_{false};
};

}  // namespace dynamics_mpc_controller

#endif  // DYNAMICS_MPC_CONTROLLER__INVERSE_DYNAMICS_MPC__CONSTRAINT__INVERSE_DYNAMICS_RNEA_WITH_EE_WRENCH_CONSTRAINT_CPPAD_HPP_
