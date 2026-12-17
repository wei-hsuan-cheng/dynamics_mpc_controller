#include "dynamics_mpc_controller/forward_dynamics_mpc/dynamics/forward_dynamics_aba_dynamics_ad.hpp"

#include <pinocchio/algorithm/aba.hpp>

namespace dynamics_mpc_controller
{

ForwardDynamicsAbaDynamicsAD::ForwardDynamicsAbaDynamicsAD(
  const ocs2::PinocchioInterface& pinocchioInterface,
  std::size_t jointDim,
  const JointFriction& jointFriction,
  const std::string& modelName,
  const std::string& modelFolder,
  bool recompileLibraries,
  bool verbose)
: pinocchio_interface_cpp_ad_(pinocchioInterface.toCppAd()),
  joint_dim_(jointDim),
  friction_parameters_(jointFriction.getParameters()),
  friction_load_dependent_(jointFriction.loadDependent())
{
  initialize(2 * joint_dim_, joint_dim_, modelName, modelFolder, recompileLibraries, verbose);
}

ForwardDynamicsAbaDynamicsAD::ForwardDynamicsAbaDynamicsAD(
  const ForwardDynamicsAbaDynamicsAD& rhs)
: ocs2::SystemDynamicsBaseAD(rhs),
  pinocchio_interface_cpp_ad_(rhs.pinocchio_interface_cpp_ad_),
  joint_dim_(rhs.joint_dim_),
  friction_parameters_(rhs.friction_parameters_),
  friction_load_dependent_(rhs.friction_load_dependent_)
{
}

ocs2::ad_vector_t ForwardDynamicsAbaDynamicsAD::systemFlowMap(
  ocs2::ad_scalar_t,
  const ocs2::ad_vector_t& state,
  const ocs2::ad_vector_t& input,
  const ocs2::ad_vector_t& parameters) const
{
  const ocs2::ad_vector_t q = state.head(static_cast<Eigen::Index>(joint_dim_));
  const ocs2::ad_vector_t v = state.segment(
    static_cast<Eigen::Index>(joint_dim_), static_cast<Eigen::Index>(joint_dim_));
  const auto tau = input.head(static_cast<Eigen::Index>(joint_dim_));

  const auto& model = pinocchio_interface_cpp_ad_.getModel();
  auto data = pinocchio_interface_cpp_ad_.getData();
  // ABA includes the reflected rotor inertia (model.armature). tau_f: joint friction (joint_friction.hpp).
  const ocs2::ad_vector_t tau_f = computeJointFrictionTorque<ocs2::ad_scalar_t>(
    model, data, q, v, parameters, friction_load_dependent_);
  const ocs2::ad_vector_t tau_rigid_body = tau - tau_f;
  const ocs2::ad_vector_t acceleration = pinocchio::aba(model, data, q, v, tau_rigid_body);

  ocs2::ad_vector_t flow(2 * joint_dim_);
  flow.head(static_cast<Eigen::Index>(joint_dim_)) = v;
  flow.tail(static_cast<Eigen::Index>(joint_dim_)) = acceleration;
  return flow;
}

}  // namespace dynamics_mpc_controller
