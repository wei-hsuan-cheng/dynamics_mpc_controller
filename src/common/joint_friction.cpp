#include "dynamics_mpc_controller/common/joint_friction.hpp"

#include <stdexcept>
#include <string>

namespace dynamics_mpc_controller
{
namespace
{

ocs2::vector_t toJointVector(
  const std::vector<double>& values,
  std::size_t jointDim,
  double fallback,
  const std::string& name)
{
  if (values.empty()) {
    return ocs2::vector_t::Constant(static_cast<Eigen::Index>(jointDim), fallback);
  }
  if (values.size() != jointDim) {
    throw std::invalid_argument(
      "model_settings.jointFriction." + name + " must contain " + std::to_string(jointDim) +
      " values, got " + std::to_string(values.size()) + ".");
  }
  for (const double value : values) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument(
        "model_settings.jointFriction." + name + " must be finite and non-negative.");
    }
  }
  return Eigen::Map<const ocs2::vector_t>(values.data(), static_cast<Eigen::Index>(values.size()));
}

}  // namespace

JointFriction JointFriction::create(
  std::size_t jointDim,
  const std::vector<double>& fc,
  const std::vector<double>& fv,
  const std::vector<double>& kc,
  const std::vector<double>& as,
  const std::vector<double>& vs,
  double coulombEpsilon)
{
  JointFriction friction;
  friction.fc = toJointVector(fc, jointDim, 0.0, "fc");
  friction.fv = toJointVector(fv, jointDim, 0.0, "fv");
  friction.kc = toJointVector(kc, jointDim, 0.0, "kc");
  friction.as = toJointVector(as, jointDim, 0.0, "as");
  friction.vs = toJointVector(vs, jointDim, 0.2, "vs");
  friction.coulomb_epsilon = coulombEpsilon;
  if ((friction.vs.array() <= 0.0).any()) {
    throw std::invalid_argument("model_settings.jointFriction.vs must be positive.");
  }
  if (!std::isfinite(coulombEpsilon) || coulombEpsilon <= 0.0) {
    throw std::invalid_argument("model_settings.jointFriction.coulombEpsilon must be positive.");
  }
  return friction;
}

bool JointFriction::active() const
{
  return (fc.array() > 0.0).any() || (fv.array() > 0.0).any() || (as.array() > 0.0).any() ||
         loadDependent();
}

bool JointFriction::loadDependent() const
{
  return (kc.array() > 0.0).any();
}

ocs2::vector_t JointFriction::getParameters() const
{
  if (!active()) {
    return ocs2::vector_t(0);
  }
  ocs2::vector_t parameters(5 * fc.size() + 1);
  parameters << fc, fv, kc, as, vs, coulomb_epsilon;
  return parameters;
}

}  // namespace dynamics_mpc_controller
