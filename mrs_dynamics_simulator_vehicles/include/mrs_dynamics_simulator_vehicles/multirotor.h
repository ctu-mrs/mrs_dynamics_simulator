#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLES_MULTIROTOR_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLES_MULTIROTOR_H

/* includes //{ */

#include <mrs_dynamics_simulator/vehicle_base.h>
#include <mrs_multirotor_simulator/uav_system/uav_system.hpp>
#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/publisher_handler.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <sensor_msgs/msg/range.hpp>
#include <mrs_msgs/msg/hw_api_actuator_cmd.hpp>
#include <mrs_msgs/msg/hw_api_control_group_cmd.hpp>
#include <mrs_msgs/msg/hw_api_attitude_rate_cmd.hpp>
#include <mrs_msgs/msg/hw_api_attitude_cmd.hpp>
#include <mrs_msgs/msg/hw_api_acceleration_hdg_rate_cmd.hpp>
#include <mrs_msgs/msg/hw_api_acceleration_hdg_cmd.hpp>
#include <mrs_msgs/msg/hw_api_velocity_hdg_rate_cmd.hpp>
#include <mrs_msgs/msg/hw_api_velocity_hdg_cmd.hpp>
#include <mrs_msgs/msg/hw_api_position_cmd.hpp>
#include <mrs_msgs/msg/tracker_command.hpp>

//}

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

namespace mms = mrs_multirotor_simulator;

/* class MultirotorAdapter //{ */

/**
 * @brief Wraps the multirotor model and its embedded flight controllers from mrs_multirotor_simulator_core
 *        into the generic DynamicsModel interface.
 *
 * Limitations given by the wrapped model: no wind, external torques are ignored.
 */
class MultirotorAdapter : public DynamicsModel {

public:
  MultirotorAdapter(const mms::MultirotorModel::ModelParams &params, const RigidBodyState &spawn)
      : uav_system_(params, spawn.position, mrs_lib::AttitudeConverter(spawn.orientation).getHeading()), g_(params.g) {
  }

  void step(const double dt, const Environment &env) override {

    const auto state = uav_system_.getState();

    const double ground_z = env.landingHeight(state.x(0), state.x(1));

    if (ground_z != last_ground_z_) {
      uav_system_.setGroundZ(ground_z);
      last_ground_z_ = ground_z;
    }

    uav_system_.applyForce(external_force_);

    uav_system_.makeStep(dt);

    external_force_.setZero();
  }

  RigidBodyState getState() const override {

    const auto s = uav_system_.getState();

    RigidBodyState state;

    state.position         = s.x;
    state.orientation      = s.R;
    state.velocity         = s.v;
    state.angular_velocity = s.omega;
    state.on_ground        = s.on_ground;

    // the model provides the specific force in the body frame
    state.acceleration = s.R * uav_system_.getImuAcceleration() - Eigen::Vector3d(0, 0, g_);

    return state;
  }

  void setState(const RigidBodyState &state) override {

    auto s = uav_system_.getState();

    s.x     = state.position;
    s.R     = state.orientation;
    s.v     = state.velocity;
    s.omega = state.angular_velocity;

    uav_system_.setState(s);
  }

  void addExternalWrench(const Eigen::Vector3d &force_world, [[maybe_unused]] const Eigen::Vector3d &torque_body) override {
    external_force_ += force_world;
  }

  double getMass() const override {
    return uav_system_.getParams().mass;
  }

  double getCollisionRadius() const override {

    const auto params = uav_system_.getParams();

    return params.arm_length + params.prop_radius;
  }

  void crash() override {
    uav_system_.crash();
  }

  bool hasCrashed() const override {
    return uav_system_.hasCrashed();
  }

  mms::UavSystem &uavSystem() {
    return uav_system_;
  }

private:
  mutable mms::UavSystem uav_system_; // its getters are not const

  double          g_;
  double          last_ground_z_  = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector3d external_force_ = Eigen::Vector3d::Zero();
};

//}

/* class Multirotor //{ */

/**
 * @brief Multirotor UAV with the same ROS interface as mrs_multirotor_simulator:
 *        the mrs_msgs HW API commands from the actuator level up to the position level.
 */
class Multirotor : public VehicleBase {

public:
  std::string getType() const override {
    return "multirotor";
  }

  // | ------- the type-specific API, e.g., for the robot plugins ------- |

  /**
   * @brief sets the reference of the embedded controllers, the same as receiving the matching HW API command, thread-safe
   *
   * @tparam RefT one of mrs_multirotor_simulator::reference::{Actuators, ControlGroup, AttitudeRate, Attitude, TiltHdgRate,
   *              AccelerationHdgRate, AccelerationHdg, VelocityHdgRate, VelocityHdg, Position}
   *
   * @return false if the reference was rejected (not initialized, wrong number of motors)
   */
  template <typename RefT>
  bool setReference(const RefT &reference);

  /**
   * @brief sets the feedforward of the embedded controllers, thread-safe
   *
   * @tparam RefT one of mrs_multirotor_simulator::reference::{AccelerationHdgRate, AccelerationHdg, VelocityHdgRate, VelocityHdg}
   */
  template <typename RefT>
  void setFeedforward(const RefT &feedforward);

  /**
   * @brief the full multirotor state (incl. the motor RPMs), thread-safe
   */
  mms::MultirotorModel::State getMultirotorState();

  mms::MultirotorModel::ModelParams getMultirotorParams();

protected:
  std::vector<std::string> defaultConfigFiles() const override;

  std::string defaultBodyFrame() const override {
    return "fcu";
  }

  std::shared_ptr<DynamicsModel> createModel() override;

  bool initializeInterface() override;

  void onInputTimeout() override;

  void publishCustom(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) override;

private:
  std::shared_ptr<MultirotorAdapter> multirotor_;

  int n_motors_ = 0;

  mms::UavSystem::INPUT_MODE last_input_mode_ = mms::UavSystem::INPUT_UNKNOWN;

  // | ------------------------- inputs ------------------------- |

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscribers_;

  /**
   * @brief subscribes a HW API command, which is converted to a reference of the embedded controllers
   */
  template <typename MsgT, typename ConvertT>
  void subscribeCommand(const std::string &topic, ConvertT convert);

  bool subscriberEnabled(const std::string &topic);

  template <typename RefT>
  static constexpr mms::UavSystem::INPUT_MODE inputModeOf();

  // | ----------------------- rangefinder ---------------------- |

  bool        rangefinder_enabled_;
  std::string rangefinder_frame_;
  double      rangefinder_max_range_;

  std::shared_ptr<mrs_lib::PublisherHandler<sensor_msgs::msg::Range>> ph_rangefinder_;

  static void calculateInertia(mms::MultirotorModel::ModelParams &params);
};

//}

/* inputModeOf() //{ */

template <typename RefT>
constexpr mms::UavSystem::INPUT_MODE Multirotor::inputModeOf() {

  namespace ref = mms::reference;

  if constexpr (std::is_same_v<RefT, ref::Actuators>) {
    return mms::UavSystem::ACTUATOR_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::ControlGroup>) {
    return mms::UavSystem::CONTROL_GROUP_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::AttitudeRate>) {
    return mms::UavSystem::ATTITUDE_RATE_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::Attitude>) {
    return mms::UavSystem::ATTITUDE_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::TiltHdgRate>) {
    return mms::UavSystem::TILT_HDG_RATE_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::AccelerationHdgRate>) {
    return mms::UavSystem::ACCELERATION_HDG_RATE_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::AccelerationHdg>) {
    return mms::UavSystem::ACCELERATION_HDG_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::VelocityHdgRate>) {
    return mms::UavSystem::VELOCITY_HDG_RATE_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::VelocityHdg>) {
    return mms::UavSystem::VELOCITY_HDG_CMD;
  } else if constexpr (std::is_same_v<RefT, ref::Position>) {
    return mms::UavSystem::POSITION_CMD;
  } else {
    static_assert(!sizeof(RefT), "unsupported multirotor reference type");
  }
}

//}

/* setReference() //{ */

template <typename RefT>
bool Multirotor::setReference(const RefT &reference) {

  if (!is_initialized_) {
    return false;
  }

  if constexpr (std::is_same_v<RefT, mms::reference::Actuators>) {
    if (int(reference.motors.size()) != n_motors_) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "[%s] the actuator reference has %d motors, expected %d", name_.c_str(),
                            int(reference.motors.size()), n_motors_);
      return false;
    }
  }

  {
    std::scoped_lock lock(mutex_model_);

    multirotor_->uavSystem().setInput(reference);

    last_input_mode_ = inputModeOf<RefT>();
  }

  markInputReceived();

  return true;
}

//}

/* setFeedforward() //{ */

template <typename RefT>
void Multirotor::setFeedforward(const RefT &feedforward) {

  if (!is_initialized_) {
    return;
  }

  std::scoped_lock lock(mutex_model_);

  multirotor_->uavSystem().setFeedforward(feedforward);
}

//}

} // namespace mrs_dynamics_simulator_vehicles

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLES_MULTIROTOR_H
