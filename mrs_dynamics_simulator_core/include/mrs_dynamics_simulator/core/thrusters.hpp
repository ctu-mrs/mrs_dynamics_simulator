#ifndef MRS_DYNAMICS_SIMULATOR_CORE_THRUSTERS_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_THRUSTERS_HPP

#include <Eigen/Dense>

#include <vector>

#include <mrs_dynamics_simulator/core/rigid_body_model.hpp>

namespace mrs_dynamics_simulator
{

struct ThrusterParams
{
  Eigen::Vector3d position      = Eigen::Vector3d::Zero();  // [m], body frame
  Eigen::Vector3d direction     = Eigen::Vector3d::UnitX(); // body frame, direction of the force for a positive command
  double          max_forward   = 10.0;                     // [N], thrust for the command +1
  double          max_reverse   = 10.0;                     // [N], thrust magnitude for the command -1
  double          time_constant = 0.1;                      // [s]
  bool            needs_water   = true;                     // produces thrust only when submerged (propellers in water)
};

/**
 * @brief A set of independent thrusters, each commanded by a normalized input in [-1, 1].
 */
class ThrusterSet {

public:
  ThrusterSet() = default;

  explicit ThrusterSet(const std::vector<ThrusterParams> &params) : params_(params) {

    for (auto &p : params_) {
      p.direction.normalize();
    }

    input_  = Eigen::VectorXd::Zero(params_.size());
    output_ = Eigen::VectorXd::Zero(params_.size());
  }

  size_t size() const {
    return params_.size();
  }

  /**
   * @brief normalized commands in [-1, 1], values out of the range are clamped
   */
  void setInput(const Eigen::VectorXd &input) {

    for (size_t i = 0; i < params_.size() && i < size_t(input.size()); i++) {
      input_(i) = clamp(input(i), -1.0, 1.0);
    }
  }

  void stop() {
    input_.setZero();
  }

  void update(const double dt) {

    for (size_t i = 0; i < params_.size(); i++) {
      output_(i) = firstOrderLag(output_(i), input_(i), params_[i].time_constant, dt);
    }
  }

  /**
   * @brief the current thrusts [N]
   */
  Eigen::VectorXd getThrusts() const {

    Eigen::VectorXd thrusts(params_.size());

    for (size_t i = 0; i < params_.size(); i++) {
      thrusts(i) = output_(i) >= 0 ? output_(i) * params_[i].max_forward : output_(i) * params_[i].max_reverse;
    }

    return thrusts;
  }

  /**
   * @brief the total wrench in the body frame
   *
   * @param state used to decide whether a thruster is submerged
   * @param env
   */
  Wrench getWrench(const RigidBodyState &state, const Environment &env) const {

    Wrench          wrench;
    Eigen::VectorXd thrusts = getThrusts();

    const auto water_surface = env.waterSurface(state.position(0), state.position(1));

    for (size_t i = 0; i < params_.size(); i++) {

      if (params_[i].needs_water) {

        const double thruster_z = (state.position + state.orientation * params_[i].position)(2);

        if (!water_surface || thruster_z > *water_surface) {
          continue;
        }
      }

      const Eigen::Vector3d force = thrusts(i) * params_[i].direction;

      wrench.force += force;
      wrench.torque += params_[i].position.cross(force);
    }

    return wrench;
  }

private:
  std::vector<ThrusterParams> params_;

  Eigen::VectorXd input_;
  Eigen::VectorXd output_; // normalized, after the actuator dynamics
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_THRUSTERS_HPP
