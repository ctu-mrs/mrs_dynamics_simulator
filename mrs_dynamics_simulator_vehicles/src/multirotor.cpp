#include <mrs_dynamics_simulator_vehicles/multirotor.h>

#include "common.h"

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* defaultConfigFiles() //{ */

std::vector<std::string> Multirotor::defaultConfigFiles() const {
  return mrs_dynamics_simulator_vehicles::defaultConfigFiles("multirotor", model_name_);
}

//}
/* createModel() //{ */

std::shared_ptr<DynamicsModel> Multirotor::createModel() {

  mms::MultirotorModel::ModelParams model_params;

  const std::string &m = model_name_;

  param_loader_->loadParam("environment/g", model_params.g);
  loadLegacyParam(*param_loader_, node_->get_logger(), "g", model_params.g, "environment/g");

  loadLayeredParam("ground/enabled", model_params.ground_enabled, "multirotor/ground/enabled", "ground/enabled");
  loadLayeredParam("individual_takeoff_platform/enabled", model_params.takeoff_patch_enabled, "multirotor/individual_takeoff_platform/enabled",
                   "individual_takeoff_platform/enabled");
  model_params.ground_z = 0.0; // updated from the environment in every step

  param_loader_->loadParam(m + "/n_motors", model_params.n_motors);
  param_loader_->loadParam(m + "/mass", model_params.mass);
  param_loader_->loadParam(m + "/arm_length", model_params.arm_length);
  param_loader_->loadParam(m + "/body_height", model_params.body_height);
  param_loader_->loadParam(m + "/air_resistance_coeff", model_params.air_resistance_coeff);
  param_loader_->loadParam(m + "/motor_time_constant", model_params.motor_time_constant);
  param_loader_->loadParam(m + "/propulsion/prop_radius", model_params.prop_radius);
  param_loader_->loadParam(m + "/propulsion/force_constant", model_params.kf);
  param_loader_->loadParam(m + "/propulsion/moment_constant", model_params.km);
  param_loader_->loadParam(m + "/propulsion/rpm/min", model_params.min_rpm);
  param_loader_->loadParam(m + "/propulsion/rpm/max", model_params.max_rpm);

  if (!param_loader_->loadedSuccessfully()) {
    return nullptr;
  }

  calculateInertia(model_params);

  model_params.allocation_matrix = param_loader_->loadMatrixDynamic2(m + "/propulsion/allocation_matrix", 4, -1);

  model_params.allocation_matrix.row(0) *= model_params.arm_length * model_params.kf;
  model_params.allocation_matrix.row(1) *= model_params.arm_length * model_params.kf;
  model_params.allocation_matrix.row(2) *= model_params.km * model_params.kf;
  model_params.allocation_matrix.row(3) *= model_params.kf;

  n_motors_ = model_params.n_motors;

  multirotor_ = std::make_shared<MultirotorAdapter>(model_params, spawn_state_);

  auto &uav = multirotor_->uavSystem();

  // | ----------------------- controllers ---------------------- |

  mms::Mixer::Params mixer_params;
  param_loader_->loadParam("multirotor/mixer/desaturation", mixer_params.desaturation);
  uav.setMixerParams(mixer_params);

  mms::RateController::Params rate_params;
  param_loader_->loadParam("multirotor/rate_controller/kp", rate_params.kp);
  param_loader_->loadParam("multirotor/rate_controller/kd", rate_params.kd);
  param_loader_->loadParam("multirotor/rate_controller/ki", rate_params.ki);
  uav.setRateControllerParams(rate_params);

  mms::AttitudeController::Params attitude_params;
  param_loader_->loadParam("multirotor/attitude_controller/kp", attitude_params.kp);
  param_loader_->loadParam("multirotor/attitude_controller/kd", attitude_params.kd);
  param_loader_->loadParam("multirotor/attitude_controller/ki", attitude_params.ki);
  param_loader_->loadParam("multirotor/attitude_controller/max_rate_roll_pitch", attitude_params.max_rate_roll_pitch);
  param_loader_->loadParam("multirotor/attitude_controller/max_rate_yaw", attitude_params.max_rate_yaw);
  uav.setAttitudeControllerParams(attitude_params);

  mms::VelocityController::Params velocity_params;
  param_loader_->loadParam("multirotor/velocity_controller/kp", velocity_params.kp);
  param_loader_->loadParam("multirotor/velocity_controller/kd", velocity_params.kd);
  param_loader_->loadParam("multirotor/velocity_controller/ki", velocity_params.ki);
  param_loader_->loadParam("multirotor/velocity_controller/max_acceleration", velocity_params.max_acceleration);
  uav.setVelocityControllerParams(velocity_params);

  mms::PositionController::Params position_params;
  param_loader_->loadParam("multirotor/position_controller/kp", position_params.kp);
  param_loader_->loadParam("multirotor/position_controller/kd", position_params.kd);
  param_loader_->loadParam("multirotor/position_controller/ki", position_params.ki);
  param_loader_->loadParam("multirotor/position_controller/max_velocity", position_params.max_velocity);
  uav.setPositionControllerParams(position_params);

  // iterate the model with zero input to initialize all its internal states
  mms::reference::Actuators actuators;
  actuators.motors = Eigen::VectorXd::Zero(n_motors_);
  uav.setInput(actuators);
  uav.makeStep(0.01);
  uav.makeStep(0.01);

  return multirotor_;
}

//}

/* initializeInterface() //{ */

bool Multirotor::initializeInterface() {

  using namespace mrs_msgs::msg;

  // | ---------------------- subscribers ---------------------- |

  subscribeCommand<HwApiActuatorCmd>("actuators_cmd", [this](const HwApiActuatorCmd &msg) -> std::optional<mms::reference::Actuators> {
    if (int(msg.motors.size()) != n_motors_) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "[%s] the actuator command has %d motors, expected %d", name_.c_str(),
                            int(msg.motors.size()), n_motors_);
      return std::nullopt;
    }
    mms::reference::Actuators cmd;
    cmd.motors = Eigen::Map<const Eigen::VectorXf>(msg.motors.data(), msg.motors.size()).cast<double>();
    return cmd;
  });

  subscribeCommand<HwApiControlGroupCmd>("control_group_cmd", [](const HwApiControlGroupCmd &msg) {
    mms::reference::ControlGroup cmd;
    cmd.roll     = msg.roll;
    cmd.pitch    = msg.pitch;
    cmd.yaw      = msg.yaw;
    cmd.throttle = msg.throttle;
    return std::optional(cmd);
  });

  subscribeCommand<HwApiAttitudeRateCmd>("attitude_rate_cmd", [](const HwApiAttitudeRateCmd &msg) {
    mms::reference::AttitudeRate cmd;
    cmd.rate_x   = msg.body_rate.x;
    cmd.rate_y   = msg.body_rate.y;
    cmd.rate_z   = msg.body_rate.z;
    cmd.throttle = msg.throttle;
    return std::optional(cmd);
  });

  subscribeCommand<HwApiAttitudeCmd>("attitude_cmd", [](const HwApiAttitudeCmd &msg) {
    mms::reference::Attitude cmd;
    cmd.orientation = mrs_lib::AttitudeConverter(msg.orientation);
    cmd.throttle    = msg.throttle;
    return std::optional(cmd);
  });

  subscribeCommand<HwApiAccelerationHdgRateCmd>("acceleration_hdg_rate_cmd", [](const HwApiAccelerationHdgRateCmd &msg) {
    return std::optional(mms::reference::AccelerationHdgRate(Eigen::Vector3d(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z), msg.heading_rate));
  });

  subscribeCommand<HwApiAccelerationHdgCmd>("acceleration_hdg_cmd", [](const HwApiAccelerationHdgCmd &msg) {
    return std::optional(mms::reference::AccelerationHdg(Eigen::Vector3d(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z), msg.heading));
  });

  subscribeCommand<HwApiVelocityHdgRateCmd>("velocity_hdg_rate_cmd", [](const HwApiVelocityHdgRateCmd &msg) {
    return std::optional(mms::reference::VelocityHdgRate(Eigen::Vector3d(msg.velocity.x, msg.velocity.y, msg.velocity.z), msg.heading_rate));
  });

  subscribeCommand<HwApiVelocityHdgCmd>("velocity_hdg_cmd", [](const HwApiVelocityHdgCmd &msg) {
    return std::optional(mms::reference::VelocityHdg(Eigen::Vector3d(msg.velocity.x, msg.velocity.y, msg.velocity.z), msg.heading));
  });

  subscribeCommand<HwApiPositionCmd>("position_cmd", [](const HwApiPositionCmd &msg) {
    mms::reference::Position cmd;
    cmd.position = Eigen::Vector3d(msg.position.x, msg.position.y, msg.position.z);
    cmd.heading  = msg.heading;
    return std::optional(cmd);
  });

  // the tracker command only provides the feedforward for the embedded controllers, it is not an input on its own
  if (subscriberEnabled("tracker_cmd")) {
    rclcpp::SubscriptionOptions options;
    options.callback_group = cbgrp_subs_;

    subscribers_.push_back(node_->create_subscription<TrackerCommand>(
        topicName("tracker_cmd"), rclcpp::SystemDefaultsQoS(),
        [this](const TrackerCommand::ConstSharedPtr msg) {
          if (!is_initialized_) {
            return;
          }

          Eigen::Vector3d velocity     = Eigen::Vector3d::Zero();
          Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
          double          heading_rate = 0;

          if (msg->use_velocity_horizontal) {
            velocity.head<2>() = Eigen::Vector2d(msg->velocity.x, msg->velocity.y);
          }

          if (msg->use_velocity_vertical) {
            velocity(2) = msg->velocity.z;
          }

          if (msg->use_heading_rate) {
            heading_rate = msg->heading_rate;
          }

          if (msg->use_acceleration) {
            acceleration = Eigen::Vector3d(msg->acceleration.x, msg->acceleration.y, msg->acceleration.z);
          }

          setFeedforward(mms::reference::VelocityHdg(velocity, 0));
          setFeedforward(mms::reference::VelocityHdgRate(velocity, heading_rate));
          setFeedforward(mms::reference::AccelerationHdg(acceleration, 0));
          setFeedforward(mms::reference::AccelerationHdgRate(acceleration, heading_rate));
        },
        options));
  }

  // | ---------------------- rangefinder ---------------------- |

  bool rangefinder_publish_tf;

  loadLayeredParam("rangefinder/enabled", rangefinder_enabled_, "multirotor/rangefinder/enabled", "publishers/rangefinder/enabled");
  loadLayeredParam("rangefinder/frame", rangefinder_frame_, "multirotor/rangefinder/frame", "frames/rangefinder/name");
  loadLayeredParam("rangefinder/publish_tf", rangefinder_publish_tf, "multirotor/rangefinder/publish_tf", "frames/rangefinder/publish_tf");
  loadLayeredParam("rangefinder/max_range", rangefinder_max_range_, "multirotor/rangefinder/max_range");

  rangefinder_frame_ = name_ + "/" + rangefinder_frame_;

  if (rangefinder_enabled_) {
    ph_rangefinder_ = std::make_shared<mrs_lib::PublisherHandler<sensor_msgs::msg::Range>>(node_, topicName("rangefinder"));
  }

  if (rangefinder_enabled_ && rangefinder_publish_tf) {

    geometry_msgs::msg::TransformStamped tf;

    tf.header.stamp            = node_->get_clock()->now();
    tf.header.frame_id         = body_frame_;
    tf.child_frame_id          = rangefinder_frame_;
    tf.transform.translation.z = -0.05;
    tf.transform.rotation      = mrs_lib::AttitudeConverter(0, 1.57, 0);

    getStaticTfBroadcaster()->sendTransform(tf);
  }

  return true;
}

//}

/* subscriberEnabled() //{ */

bool Multirotor::subscriberEnabled(const std::string &topic) {

  // the MRS Multirotor Simulator calls the actuators_cmd subscriber "actuators_group_cmd"
  const std::string legacy_name = topic == "actuators_cmd" ? "actuators_group_cmd" : topic;

  bool enabled;
  loadLayeredParam("subscribers/" + topic, enabled, "multirotor/subscribers/" + topic, "subscribers/" + legacy_name + "/enabled");

  if (!enabled) {
    RCLCPP_INFO(node_->get_logger(), "[%s] the '%s' subscriber is disabled", name_.c_str(), topic.c_str());
  }

  return enabled;
}

//}

/* subscribeCommand() //{ */

template <typename MsgT, typename ConvertT>
void Multirotor::subscribeCommand(const std::string &topic, ConvertT convert) {

  if (!subscriberEnabled(topic)) {
    return;
  }

  rclcpp::SubscriptionOptions options;
  options.callback_group = cbgrp_subs_;

  subscribers_.push_back(node_->create_subscription<MsgT>(
      topicName(topic), rclcpp::SystemDefaultsQoS(),
      [this, convert](const typename MsgT::ConstSharedPtr msg) {
        if (!is_initialized_) {
          return;
        }

        const auto cmd = convert(*msg);

        if (cmd) {
          setReference(*cmd);
        }
      },
      options));
}

//}

/* getMultirotorState() //{ */

mms::MultirotorModel::State Multirotor::getMultirotorState() {

  std::scoped_lock lock(mutex_model_);

  return multirotor_->uavSystem().getState();
}

//}

/* getMultirotorParams() //{ */

mms::MultirotorModel::ModelParams Multirotor::getMultirotorParams() {

  std::scoped_lock lock(mutex_model_);

  return multirotor_->uavSystem().getParams();
}

//}

/* onInputTimeout() //{ */

void Multirotor::onInputTimeout() {

  auto &uav = multirotor_->uavSystem();

  const auto   state   = uav.getState();
  const double heading = mrs_lib::AttitudeConverter(state.R).getHeading();

  switch (last_input_mode_) {

  case mms::UavSystem::POSITION_CMD: {
    mms::reference::Position cmd;
    cmd.position = state.x;
    cmd.heading  = heading;
    uav.setInput(cmd);
    break;
  }

  case mms::UavSystem::VELOCITY_HDG_CMD: {
    uav.setInput(mms::reference::VelocityHdg(Eigen::Vector3d::Zero(), heading));
    break;
  }

  case mms::UavSystem::VELOCITY_HDG_RATE_CMD: {
    uav.setInput(mms::reference::VelocityHdgRate(Eigen::Vector3d::Zero(), 0));
    break;
  }

  case mms::UavSystem::ACCELERATION_HDG_CMD: {
    uav.setInput(mms::reference::AccelerationHdg(Eigen::Vector3d::Zero(), heading));
    break;
  }

  case mms::UavSystem::ACCELERATION_HDG_RATE_CMD: {
    uav.setInput(mms::reference::AccelerationHdgRate(Eigen::Vector3d::Zero(), 0));
    break;
  }

  case mms::UavSystem::ATTITUDE_CMD: {
    mms::reference::Attitude cmd;
    cmd.orientation = mrs_lib::AttitudeConverter(0, 0, heading);
    cmd.throttle    = 0.0;
    uav.setInput(cmd);
    break;
  }

  case mms::UavSystem::TILT_HDG_RATE_CMD: {
    mms::reference::TiltHdgRate cmd;
    cmd.tilt_vector = Eigen::Vector3d(0, 0, 1);
    cmd.throttle    = 0.0;
    uav.setInput(cmd);
    break;
  }

  case mms::UavSystem::ATTITUDE_RATE_CMD: {
    uav.setInput(mms::reference::AttitudeRate());
    break;
  }

  case mms::UavSystem::CONTROL_GROUP_CMD: {
    uav.setInput(mms::reference::ControlGroup());
    break;
  }

  case mms::UavSystem::ACTUATOR_CMD: {
    mms::reference::Actuators cmd;
    cmd.motors = Eigen::VectorXd::Zero(n_motors_);
    uav.setInput(cmd);
    break;
  }

  case mms::UavSystem::INPUT_UNKNOWN: {
    uav.setInput();
    break;
  }
  }
}

//}

/* publishCustom() //{ */

void Multirotor::publishCustom(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) {

  if (!ph_rangefinder_) {
    return;
  }

  // pointing along -body_z
  const Eigen::Vector3d body_z = state.orientation.col(2);

  double range = rangefinder_max_range_ + 1.0;

  if (body_z(2) > 0) {

    const double height = state.position(2) - env.landingHeight(state.position(0), state.position(1));

    range = std::min(height / body_z(2) + 0.01, rangefinder_max_range_ + 1.0);
  }

  sensor_msgs::msg::Range msg;

  msg.header.frame_id = rangefinder_frame_;
  msg.header.stamp    = stamp;
  msg.max_range       = rangefinder_max_range_;
  msg.min_range       = 0.0;
  msg.range           = range;
  msg.radiation_type  = msg.INFRARED;
  msg.field_of_view   = 0.01;

  ph_rangefinder_->publish(msg);
}

//}

/* calculateInertia() //{ */

void Multirotor::calculateInertia(mms::MultirotorModel::ModelParams &params) {

  params.J       = Eigen::Matrix3d::Zero();
  params.J(0, 0) = params.mass * (3.0 * params.arm_length * params.arm_length + params.body_height * params.body_height) / 12.0;
  params.J(1, 1) = params.mass * (3.0 * params.arm_length * params.arm_length + params.body_height * params.body_height) / 12.0;
  params.J(2, 2) = (params.mass * params.arm_length * params.arm_length) / 2.0;
}

//}

} // namespace mrs_dynamics_simulator_vehicles

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_dynamics_simulator_vehicles::Multirotor, mrs_dynamics_simulator::Vehicle)
