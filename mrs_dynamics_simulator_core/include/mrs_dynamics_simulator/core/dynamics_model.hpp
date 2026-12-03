#ifndef MRS_DYNAMICS_SIMULATOR_CORE_DYNAMICS_MODEL_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_DYNAMICS_MODEL_HPP

#include <Eigen/Dense>

#include <string>

#include <mrs_dynamics_simulator/core/environment.hpp>

namespace mrs_dynamics_simulator
{

/**
 * @brief The state every simulated vehicle exposes, regardless of its type.
 *
 * Everything the simulator does across vehicles (collisions, pose publishing, world plugins)
 * works only with this. Model-specific internal states (motor speeds, propellant mass, ...)
 * stay inside the particular model.
 */
struct RigidBodyState
{
  Eigen::Vector3d position         = Eigen::Vector3d::Zero();     // [m], world frame
  Eigen::Matrix3d orientation      = Eigen::Matrix3d::Identity(); // body -> world rotation
  Eigen::Vector3d velocity         = Eigen::Vector3d::Zero();     // [m/s], world frame
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();     // [rad/s], body frame
  Eigen::Vector3d acceleration     = Eigen::Vector3d::Zero();     // [m/s^2], world frame, kinematic (without gravity)
  bool            on_ground        = false;

  /**
   * @brief what an ideal accelerometer placed at the body origin would measure [m/s^2], body frame
   */
  Eigen::Vector3d specificForce(const double g) const {
    return orientation.transpose() * (acceleration + Eigen::Vector3d(0, 0, g));
  }
};

/**
 * @brief Abstract dynamics model of a single vehicle.
 *
 * A model knows nothing about ROS. Its inputs are model-specific and set through the concrete
 * class, the simulator only steps it and reads its rigid-body state.
 */
class DynamicsModel {

public:
  virtual ~DynamicsModel() = default;

  /**
   * @brief integrates the model by dt seconds
   */
  virtual void step(const double dt, const Environment &env) = 0;

  virtual RigidBodyState getState() const = 0;

  /**
   * @brief overrides the rigid-body state, e.g., for teleporting the vehicle
   */
  virtual void setState(const RigidBodyState &state) = 0;

  /**
   * @brief adds an external wrench acting on the body during the next step(), cleared afterwards
   *
   * @param force_world force [N] in the world frame, acting in the center of mass
   * @param torque_body torque [Nm] in the body frame
   */
  virtual void addExternalWrench(const Eigen::Vector3d &force_world, const Eigen::Vector3d &torque_body = Eigen::Vector3d::Zero()) = 0;

  /**
   * @brief the current total mass [kg]
   */
  virtual double getMass() const = 0;

  /**
   * @brief radius of the sphere (centered in the body origin) used for vehicle-vehicle collisions [m]
   */
  virtual double getCollisionRadius() const = 0;

  /**
   * @brief disables the vehicle's propulsion permanently, the body keeps being simulated
   */
  virtual void crash() {
    crashed_ = true;
  }

  virtual bool hasCrashed() const {
    return crashed_;
  }

protected:
  bool crashed_ = false;
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_DYNAMICS_MODEL_HPP
