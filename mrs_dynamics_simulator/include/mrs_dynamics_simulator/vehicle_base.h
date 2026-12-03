#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLE_BASE_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLE_BASE_H

/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/publisher_handler.h>
#include <mrs_lib/attitude_converter.h>

#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>

#include <tf2_ros/static_transform_broadcaster.h>

#include <mrs_dynamics_simulator/vehicle.h>
#include <mrs_dynamics_simulator/imu_sensor.h>
#include <mrs_dynamics_simulator/legacy_params.h>

#include <atomic>
#include <mutex>

//}

namespace mrs_dynamics_simulator
{

/**
 * @brief Common implementation of a Vehicle, wrapping any DynamicsModel.
 *
 * Provides:
 *   * loading of the vehicle's parameters (the simulator's YAMLs + the type's default configs),
 *   * spawning,
 *   * thread-safe access to the model,
 *   * input timeout handling,
 *   * the topics common to all vehicles: ~/<name>/odom, ~/<name>/on_ground and the world->body TF,
 *   * the IMUs: the main one (~/<name>/imu) in the body frame origin and any number of additional ones
 *     (~/<name>/imu_<imu_name>) placed anywhere on the body, all with the configurable (spectrally-shaped) noise.
 *
 * A derived vehicle type implements createModel() and its own ROS interface (initializeInterface(),
 * publishCustom(), the input callbacks).
 */
class VehicleBase : public Vehicle {

public:
  bool initialize(const std::shared_ptr<VehicleCommonHandlers_t> &common_handlers, const std::shared_ptr<VehiclePrivateHandlers_t> &private_handlers) final;

  void update(const double dt, const rclcpp::Time &sim_time, const Environment &env) final;

  RigidBodyState getState() override;
  void           setState(const RigidBodyState &state) override;
  void           addExternalWrench(const Eigen::Vector3d &force_world, const Eigen::Vector3d &torque_body = Eigen::Vector3d::Zero()) override;
  double         getMass() override;
  double         getCollisionRadius() override;
  void           crash() override;
  bool           hasCrashed() override;
  std::string    getName() const override;

protected:
  // | ------------------ to be implemented ------------------ |

  /**
   * @brief creates the dynamics model, the model's params are under "<model_name_>/..." in param_loader_
   *
   * The spawn state is already in spawn_state_, it gets applied by setState() after this returns.
   *
   * @return nullptr on failure
   */
  virtual std::shared_ptr<DynamicsModel> createModel() = 0;

  /**
   * @brief creates the type-specific publishers, subscribers and services
   */
  virtual bool initializeInterface() = 0;

  /**
   * @brief YAML files with the defaults of this vehicle type. They have lower priority than the simulator's configs.
   */
  virtual std::vector<std::string> defaultConfigFiles() const {
    return {};
  }

  virtual std::string defaultBodyFrame() const {
    return "base_link";
  }

  /**
   * @brief called when no input came for longer than input_timeout, mutex_model_ is locked
   */
  virtual void onInputTimeout() {
  }

  /**
   * @brief called before each model step, mutex_model_ is locked
   */
  virtual void beforeStep([[maybe_unused]] const double dt, [[maybe_unused]] const Environment &env) {
  }

  /**
   * @brief publishes the type-specific outputs after each step, mutex_model_ is NOT locked
   */
  virtual void publishCustom([[maybe_unused]] const RigidBodyState &state, [[maybe_unused]] const rclcpp::Time &stamp,
                             [[maybe_unused]] const Environment &env) {
  }

  // | ------------------- for derived types ------------------ |

  /**
   * @brief to be called by the input callbacks, resets the input timeout
   */
  void markInputReceived();

  /**
   * @brief the private topic name for this vehicle: "~/<name>/<topic>"
   */
  std::string topicName(const std::string &topic) const;

  rclcpp::Time getSimTime();

  rclcpp::Node::SharedPtr               node_;
  rclcpp::CallbackGroup::SharedPtr      cbgrp_subs_;
  rclcpp::CallbackGroup::SharedPtr      cbgrp_ss_;
  std::shared_ptr<mrs_lib::ParamLoader> param_loader_;

  std::string name_;
  std::string model_name_;
  std::string world_frame_;
  std::string body_frame_;

  std::shared_ptr<DynamicsModel> model_;
  std::mutex                     mutex_model_;

  RigidBodyState spawn_state_; ///< loaded before createModel() is called

  /**
   * @brief the static TF broadcaster of this vehicle, for the sensor frames
   */
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> getStaticTfBroadcaster();

  /**
   * @brief loads a param with the defaults overridable per vehicle, in the order of precedence:
   *
   *   1. "<name>/<key>",
   *   2. legacy_key (global, from the MRS Multirotor Simulator configs), if not empty,
   *   3. default_key (required).
   */
  template <typename T>
  void loadLayeredParam(const std::string &key, T &value, const std::string &default_key, const std::string &legacy_key = "") {

    param_loader_->loadParam(default_key, value);

    if (!legacy_key.empty()) {
      loadLegacyParam(*param_loader_, node_->get_logger(), legacy_key, value, name_ + "/" + key + "' or '" + default_key);
    }

    param_loader_->loadParam(name_ + "/" + key, value, value);
  }

  /**
   * @brief loadLayeredParam() with the default in "vehicle_defaults/<key>"
   */
  template <typename T>
  void loadVehicleParam(const std::string &key, T &value, const std::string &legacy_key = "") {
    loadLayeredParam(key, value, "vehicle_defaults/" + key, legacy_key);
  }

  std::atomic<bool> is_initialized_ = false;

private:
  double input_timeout_;
  bool   publish_tf_;
  bool   iterate_without_input_;

  std::atomic<double> time_last_input_ = -1.0; // [s] of the sim time, < 0 = no input yet / already timeouted
  std::atomic<double> sim_time_        = 0.0;  // [s]

  std::shared_ptr<mrs_lib::TransformBroadcaster> tf_broadcaster_;

  std::shared_ptr<mrs_lib::PublisherHandler<nav_msgs::msg::Odometry>> ph_odom_;
  std::shared_ptr<mrs_lib::PublisherHandler<std_msgs::msg::Bool>>     ph_on_ground_;

  void publishCommon(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env);

  // | -------------------------- IMUs -------------------------- |

  std::shared_ptr<ImuSensor>              imu_;             // the main IMU, in the body frame origin
  std::vector<std::shared_ptr<ImuSensor>> additional_imus_; // anywhere on the body
  std::shared_ptr<ImuShapingFilters>      imu_shaping_filters_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  // angular acceleration of the body (finite difference), needed for the IMUs placed out of the body frame origin
  Eigen::Vector3d omega_prev_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_dot_  = Eigen::Vector3d::Zero();

  bool initializeImus(const bool main_imu_enabled);

  ImuNoiseParams_t loadImuNoiseParams(const std::string &key_prefix, const std::optional<ImuNoiseParams_t> &defaults);
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLE_BASE_H
