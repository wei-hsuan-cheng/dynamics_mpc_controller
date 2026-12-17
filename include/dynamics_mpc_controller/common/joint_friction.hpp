#ifndef DYNAMICS_MPC_CONTROLLER__COMMON__JOINT_FRICTION_HPP_
#define DYNAMICS_MPC_CONTROLLER__COMMON__JOINT_FRICTION_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

#include <cppad/cg.hpp>
#include <ocs2_core/Types.h>
#include <ocs2_core/automatic_differentiation/Types.h>
#include <pinocchio/algorithm/rnea.hpp>

namespace dynamics_mpc_controller
{

// Friction of the model joints, a sliding law (Coulomb, load-dependent, viscous, Stribeck):
//
//   tau_f = (fc + kc * |tau_load|) * tanh(v / coulomb_epsilon) + fv * v
//         + as * exp(-(v / vs)^2) * tanh(v / coulomb_epsilon)
//
// tau_f is the extra motor torque that overcomes the friction. tau_load is the gravity torque g(q).
// One entry per joint, in the order of the Pinocchio model. All zero = no friction.
struct JointFriction
{
  ocs2::vector_t fc;                      // Coulomb friction [Nm]
  ocs2::vector_t fv;                      // viscous friction [Nm/(rad/s)]
  ocs2::vector_t kc;                      // load-dependent Coulomb coefficient [-]
  ocs2::vector_t as;                      // Stribeck amplitude [Nm]
  ocs2::vector_t vs;                      // Stribeck velocity [rad/s], > 0
  ocs2::scalar_t coulomb_epsilon{0.01};   // Coulomb transition width [rad/s], > 0

  // An empty array means zero for every joint (vs: 0.2). Throws std::invalid_argument on a wrong size or value.
  static JointFriction create(
    std::size_t jointDim,
    const std::vector<double>& fc,
    const std::vector<double>& fv,
    const std::vector<double>& kc,
    const std::vector<double>& as,
    const std::vector<double>& vs,
    double coulombEpsilon);

  // True if any joint has friction.
  bool active() const;
  // True if any joint has kc > 0, i.e. the law needs tau_load.
  bool loadDependent() const;
  // [fc; fv; kc; as; vs; coulomb_epsilon], the parameter vector of the generated libraries. Empty if not active.
  ocs2::vector_t getParameters() const;
};

template<typename SCALAR>
SCALAR smoothSign(const SCALAR& velocity, const SCALAR& coulomb_epsilon)
{
  using std::tanh;  // CppAD's overload is found by argument-dependent lookup
  return tanh(velocity / coulomb_epsilon);
}

// The friction law above, for scalar_t and ad_scalar_t. parameters: JointFriction::getParameters().
template<typename SCALAR>
Eigen::Matrix<SCALAR, Eigen::Dynamic, 1> computeFrictionCompensation(
  const Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>& v,
  const Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>& tau_load,
  const Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>& parameters)
{
  using std::abs;
  using std::exp;
  const Eigen::Index nv = v.size();
  const auto fc = parameters.segment(0, nv);
  const auto fv = parameters.segment(nv, nv);
  const auto kc = parameters.segment(2 * nv, nv);
  const auto as = parameters.segment(3 * nv, nv);
  const auto vs = parameters.segment(4 * nv, nv);
  const SCALAR coulomb_epsilon = parameters(5 * nv);

  Eigen::Matrix<SCALAR, Eigen::Dynamic, 1> tau_friction(nv);
  for (Eigen::Index i = 0; i < nv; ++i) {
    const SCALAR r = v(i) / vs(i);
    const SCALAR stribeck = as(i) * exp(-r * r) * smoothSign<SCALAR>(v(i), coulomb_epsilon);
    // An empty tau_load leaves the load-dependent part out (no joint uses it).
    const SCALAR coulomb =
      tau_load.size() == nv ? SCALAR(fc(i) + kc(i) * abs(tau_load(i))) : SCALAR(fc(i));
    tau_friction(i) = coulomb * smoothSign<SCALAR>(v(i), coulomb_epsilon) + fv(i) * v(i) + stribeck;
  }
  return tau_friction;
}

// tau_f at (q, v) for a fixed-base model; zero if parameters is empty (no friction).
template<typename SCALAR, typename MODEL, typename DATA>
Eigen::Matrix<SCALAR, Eigen::Dynamic, 1> computeJointFrictionTorque(
  const MODEL& model,
  DATA& data,
  const Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>& q,
  const Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>& v,
  const Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>& parameters,
  bool loadDependent)
{
  using Vector = Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>;
  if (parameters.size() == 0) {
    return Vector::Zero(v.size());
  }
  Vector tau_load;
  if (loadDependent) {
    tau_load = pinocchio::computeGeneralizedGravity(model, data, q);
  }
  return computeFrictionCompensation<SCALAR>(v, tau_load, parameters);
}

}  // namespace dynamics_mpc_controller

#endif  // DYNAMICS_MPC_CONTROLLER__COMMON__JOINT_FRICTION_HPP_
