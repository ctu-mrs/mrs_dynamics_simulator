#include <mrs_dynamics_simulator/vehicle_base.h>

#include <random>
#include <regex>
#include <set>

namespace mrs_dynamics_simulator
{

/* initialize() //{ */

bool VehicleBase::initialize(const std::shared_ptr<VehicleCommonHandlers_t>  &common_handlers,
                             const std::shared_ptr<VehiclePrivateHandlers_t> &private_handlers) {

  node_           = common_handlers->node;
  tf_broadcaster_ = common_handlers->transform_broadcaster;
  world_frame_    = common_handlers->world_frame;
  name_           = private_handlers->name;
  model_name_     = private_handlers->model;

  cbgrp_subs_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbgrp_ss_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  imu_shaping_filters_ = common_handlers->imu_shaping_filters;

  // | ---------------------- param loading --------------------- |

  // the simulator's configs (custom config first) take precedence over the type's defaults
  param_loader_ = std::make_shared<mrs_lib::ParamLoader>(node_, std::string(node_->get_name()) + "/" + name_);
  param_loader_->copyYamls(*private_handlers->parent_param_loader);

  for (const auto &config_file : defaultConfigFiles()) {

    RCLCPP_INFO(node_->get_logger(), "[%s] loading the default config '%s'", name_.c_str(), config_file.c_str());

    if (!param_loader_->addYamlFile(config_file)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] could not load '%s'", name_.c_str(), config_file.c_str());
      return false;
    }
  }

  loadVehicleParam("input_timeout", input_timeout_, "input_timeout");
  loadVehicleParam("iterate_without_input", iterate_without_input_, "iterate_without_input");
  loadVehicleParam("publish_tf", publish_tf_, "frames/fcu/publish_tf");

  bool pub_odom, pub_imu, pub_on_ground;

  loadVehicleParam("publishers/odometry", pub_odom, "publishers/odometry/enabled");
  loadVehicleParam("publishers/imu", pub_imu, "publishers/imu/enabled");
  loadVehicleParam("publishers/on_ground", pub_on_ground);

  body_frame_ = defaultBodyFrame();
  loadLegacyParam(*param_loader_, node_->get_logger(), "frames/fcu/name", body_frame_, name_ + "/body_frame");
  param_loader_->loadParam(name_ + "/body_frame", body_frame_, body_frame_);
  body_frame_ = name_ + "/" + body_frame_;

  bool prefix_world_frame;
  loadVehicleParam("prefix_world_frame", prefix_world_frame, "frames/world/prefix_with_uav_name");

  if (prefix_world_frame) {
    world_frame_ = name_ + "/" + world_frame_;
  }

  // | ------------------------- spawn ------------------------- |

  double spawn_x, spawn_y, spawn_z, spawn_heading, spawn_roll, spawn_pitch, spawn_forward_velocity;

  param_loader_->loadParam(name_ + "/spawn/x", spawn_x);
  param_loader_->loadParam(name_ + "/spawn/y", spawn_y);
  param_loader_->loadParam(name_ + "/spawn/z", spawn_z);
  param_loader_->loadParam(name_ + "/spawn/heading", spawn_heading);
  param_loader_->loadParam(name_ + "/spawn/roll", spawn_roll, 0.0);
  param_loader_->loadParam(name_ + "/spawn/pitch", spawn_pitch, 0.0);
  param_loader_->loadParam(name_ + "/spawn/forward_velocity", spawn_forward_velocity, 0.0);

  bool   randomize_spawn;
  double randomization_x, randomization_y, randomization_z;

  loadVehicleParam("spawn_randomization/enabled", randomize_spawn, "randomization/enabled");
  loadVehicleParam("spawn_randomization/bounds/x", randomization_x, "randomization/bounds/x");
  loadVehicleParam("spawn_randomization/bounds/y", randomization_y, "randomization/bounds/y");
  loadVehicleParam("spawn_randomization/bounds/z", randomization_z, "randomization/bounds/z");

  if (randomize_spawn) {

    std::random_device                     rd;
    std::mt19937                           gen(rd());
    std::uniform_real_distribution<double> unit(-1.0, 1.0);

    spawn_x += randomization_x * unit(gen);
    spawn_y += randomization_y * unit(gen);
    spawn_z += randomization_z * unit(gen);
    spawn_heading += M_PI * unit(gen);

    RCLCPP_INFO(node_->get_logger(), "[%s] randomized spawn: [%.2f, %.2f, %.2f], heading %.2f", name_.c_str(), spawn_x, spawn_y, spawn_z, spawn_heading);
  }

  if (!param_loader_->loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] could not load all the common parameters", name_.c_str());
    return false;
  }

  spawn_state_.position    = Eigen::Vector3d(spawn_x, spawn_y, spawn_z);
  spawn_state_.orientation = (Eigen::AngleAxisd(spawn_heading, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(spawn_pitch, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(spawn_roll, Eigen::Vector3d::UnitX()))
                                 .toRotationMatrix();
  spawn_state_.velocity = spawn_state_.orientation * Eigen::Vector3d(spawn_forward_velocity, 0, 0);

  // | ------------------------- model ------------------------- |

  model_ = createModel();

  if (!model_ || !param_loader_->loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] could not create the model '%s'", name_.c_str(), model_name_.c_str());
    return false;
  }

  model_->setState(spawn_state_);

  // | ----------------------- publishers ---------------------- |

  if (pub_odom) {
    ph_odom_ = std::make_shared<mrs_lib::PublisherHandler<nav_msgs::msg::Odometry>>(node_, topicName("odom"));
  }

  if (pub_on_ground) {
    ph_on_ground_ = std::make_shared<mrs_lib::PublisherHandler<std_msgs::msg::Bool>>(node_, topicName("on_ground"));
  }

  // | -------------------------- IMUs -------------------------- |

  if (!imu_shaping_filters_) {
    imu_shaping_filters_ = std::make_shared<ImuShapingFilters>(node_, *param_loader_);
  }

  try {
    if (!initializeImus(pub_imu)) {
      return false;
    }
  }
  catch (const std::exception &e) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] could not initialize the IMUs: %s", name_.c_str(), e.what());
    return false;
  }

  omega_prev_ = model_->getState().angular_velocity;

  // | -------------------- type's interface ------------------- |

  if (!initializeInterface()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] could not initialize the ROS interface", name_.c_str());
    return false;
  }

  if (!param_loader_->loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] could not load all parameters", name_.c_str());
    return false;
  }

  is_initialized_ = true;

  RCLCPP_INFO(node_->get_logger(), "[%s] initialized, type '%s', model '%s'", name_.c_str(), getType().c_str(), model_name_.c_str());

  return true;
}

//}

/* update() //{ */

void VehicleBase::update(const double dt, const rclcpp::Time &sim_time, const Environment &env) {

  if (!is_initialized_) {
    return;
  }

  sim_time_ = sim_time.seconds();

  RigidBodyState state;

  {
    std::scoped_lock lock(mutex_model_);

    // | ------------------- input timeout ------------------ |

    const double time_last_input = time_last_input_;

    if (time_last_input >= 0 && sim_time.seconds() - time_last_input > input_timeout_) {

      RCLCPP_WARN(node_->get_logger(), "[%s] input timeouted", name_.c_str());

      onInputTimeout();

      time_last_input_ = -1.0;
    }

    // | -------------------- model step -------------------- |

    if (iterate_without_input_ || time_last_input_ >= 0) {

      beforeStep(dt, env);

      model_->step(dt, env);
    }

    state = model_->getState();
  }

  // angular acceleration, needed for the IMUs placed out of the body frame origin
  if (dt > 0) {
    omega_dot_ = (state.angular_velocity - omega_prev_) / dt;
  }

  omega_prev_ = state.angular_velocity;

  publishCommon(state, sim_time, env);

  publishCustom(state, sim_time, env);
}

//}

// | ------------------- thread-safe accessors ------------------ |

/* getState() //{ */

RigidBodyState VehicleBase::getState() {

  std::scoped_lock lock(mutex_model_);

  return model_->getState();
}

//}

/* setState() //{ */

void VehicleBase::setState(const RigidBodyState &state) {

  std::scoped_lock lock(mutex_model_);

  model_->setState(state);
}

//}

/* addExternalWrench() //{ */

void VehicleBase::addExternalWrench(const Eigen::Vector3d &force_world, const Eigen::Vector3d &torque_body) {

  std::scoped_lock lock(mutex_model_);

  model_->addExternalWrench(force_world, torque_body);
}

//}

/* getMass() //{ */

double VehicleBase::getMass() {

  std::scoped_lock lock(mutex_model_);

  return model_->getMass();
}

//}

/* getCollisionRadius() //{ */

double VehicleBase::getCollisionRadius() {

  std::scoped_lock lock(mutex_model_);

  return model_->getCollisionRadius();
}

//}

/* crash() //{ */

void VehicleBase::crash() {

  std::scoped_lock lock(mutex_model_);

  model_->crash();
}

//}

/* hasCrashed() //{ */

bool VehicleBase::hasCrashed() {

  std::scoped_lock lock(mutex_model_);

  return model_->hasCrashed();
}

//}

/* getName() //{ */

std::string VehicleBase::getName() const {
  return name_;
}

//}

// | --------------------- for derived types -------------------- |

/* markInputReceived() //{ */

void VehicleBase::markInputReceived() {
  time_last_input_ = sim_time_.load();
}

//}

/* topicName() //{ */

std::string VehicleBase::topicName(const std::string &topic) const {
  return "~/" + name_ + "/" + topic;
}

//}

/* getSimTime() //{ */

rclcpp::Time VehicleBase::getSimTime() {
  return rclcpp::Time(static_cast<int64_t>(sim_time_ * 1e9), RCL_ROS_TIME);
}

//}

// | ------------------------- private ------------------------- |

/* publishCommon() //{ */

void VehicleBase::publishCommon(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) {

  const geometry_msgs::msg::Quaternion orientation = mrs_lib::AttitudeConverter(state.orientation);

  if (ph_odom_) {

    nav_msgs::msg::Odometry odom;

    odom.header.stamp    = stamp;
    odom.header.frame_id = world_frame_;
    odom.child_frame_id  = body_frame_;

    odom.pose.pose.position.x  = state.position(0);
    odom.pose.pose.position.y  = state.position(1);
    odom.pose.pose.position.z  = state.position(2);
    odom.pose.pose.orientation = orientation;

    // twist in the body frame (child_frame_id)
    const Eigen::Vector3d vel_body = state.orientation.transpose() * state.velocity;

    odom.twist.twist.linear.x  = vel_body(0);
    odom.twist.twist.linear.y  = vel_body(1);
    odom.twist.twist.linear.z  = vel_body(2);
    odom.twist.twist.angular.x = state.angular_velocity(0);
    odom.twist.twist.angular.y = state.angular_velocity(1);
    odom.twist.twist.angular.z = state.angular_velocity(2);

    ph_odom_->publish(odom);
  }

  if (imu_ || !additional_imus_.empty()) {

    const Eigen::Vector3d specific_force = state.specificForce(env.g);

    if (imu_) {
      imu_->publish(stamp, state, specific_force, omega_dot_);
    }

    for (auto &imu : additional_imus_) {
      imu->publish(stamp, state, specific_force, omega_dot_);
    }
  }

  if (ph_on_ground_) {

    std_msgs::msg::Bool msg;

    msg.data = state.on_ground;

    ph_on_ground_->publish(msg);
  }

  if (publish_tf_ && tf_broadcaster_) {

    geometry_msgs::msg::TransformStamped tf;

    tf.header.stamp    = stamp;
    tf.header.frame_id = world_frame_;
    tf.child_frame_id  = body_frame_;

    tf.transform.translation.x = state.position(0);
    tf.transform.translation.y = state.position(1);
    tf.transform.translation.z = state.position(2);
    tf.transform.rotation      = orientation;

    tf_broadcaster_->sendTransform(tf);
  }
}

//}

/* initializeImus() //{ */

bool VehicleBase::initializeImus(const bool main_imu_enabled) {

  // | ------------------------ main IMU ------------------------ |

  const ImuNoiseParams_t main_imu_noise_params = loadImuNoiseParams("imu/noise/", std::nullopt);

  if (main_imu_enabled) {

    bool publish_noiseless;
    loadVehicleParam("imu/publish_noiseless", publish_noiseless, "imu/publish_noiseless");

    ImuSensorParams_t imu_params;

    imu_params.topic                = topicName("imu");
    imu_params.noiseless_topic      = publish_noiseless ? topicName("imu_default") : "";
    imu_params.service_prefix       = topicName("");
    imu_params.noise_toggle_service = "set_imu_noise";
    imu_params.frame_id             = body_frame_;
    imu_params.noise                = main_imu_noise_params;

    imu_ = std::make_shared<ImuSensor>(node_, cbgrp_ss_, imu_params, imu_shaping_filters_);
  }

  // | --------------------- additional IMUs -------------------- |

  std::vector<std::string> additional_imu_names;
  std::string              additional_imus_prefix = name_ + "/additional_imus/";

  if (!param_loader_->loadParam(name_ + "/additional_imus/names", additional_imu_names, std::vector<std::string>())) {

    // legacy: in the MRS Multirotor Simulator, the additional IMUs are global, i.e., the same for all the UAVs
    if (loadLegacyParam(*param_loader_, node_->get_logger(), "additional_imus/names", additional_imu_names, "<vehicle_name>/additional_imus")) {
      additional_imus_prefix = "additional_imus/";
    }
  }

  std::set<std::string>                             used_names;
  std::vector<geometry_msgs::msg::TransformStamped> static_tfs;

  for (const auto &imu_name : additional_imu_names) {

    if (!std::regex_match(imu_name, std::regex("[a-zA-Z0-9_]+"))) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] invalid additional IMU name '%s', only [a-zA-Z0-9_] are allowed", name_.c_str(), imu_name.c_str());
      return false;
    }

    if (!used_names.insert(imu_name).second) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] duplicate additional IMU name '%s'", name_.c_str(), imu_name.c_str());
      return false;
    }

    const std::string prefix = additional_imus_prefix + imu_name + "/";

    std::string     frame;
    bool            publish_tf;
    bool            publish_noiseless;
    Eigen::Vector3d position;
    Eigen::Vector3d orientation_rpy;

    param_loader_->loadParam(prefix + "frame", frame, "imu_" + imu_name);
    param_loader_->loadParam(prefix + "publish_tf", publish_tf, true);
    param_loader_->loadParam(prefix + "publish_noiseless", publish_noiseless, true);
    param_loader_->loadMatrixStatic(prefix + "position", position);
    param_loader_->loadMatrixStatic(prefix + "orientation", orientation_rpy);

    ImuSensorParams_t imu_params;

    imu_params.topic                = topicName("imu_" + imu_name);
    imu_params.noiseless_topic      = publish_noiseless ? topicName("imu_" + imu_name + "_default") : "";
    imu_params.service_prefix       = topicName("imu_" + imu_name + "/");
    imu_params.noise_toggle_service = "set_noise";
    imu_params.frame_id             = name_ + "/" + frame;
    imu_params.position             = position;
    imu_params.orientation          = mrs_lib::AttitudeConverter(orientation_rpy(0), orientation_rpy(1), orientation_rpy(2));
    imu_params.noise                = loadImuNoiseParams(prefix + "noise/", main_imu_noise_params);

    auto imu = std::make_shared<ImuSensor>(node_, cbgrp_ss_, imu_params, imu_shaping_filters_);

    if (publish_tf) {
      static_tfs.push_back(imu->getStaticTF(body_frame_, node_->get_clock()->now()));
    }

    additional_imus_.push_back(imu);

    RCLCPP_INFO(node_->get_logger(), "[%s] additional IMU '%s' initialized (frame '%s', noise %s, shaping filter '%s')", name_.c_str(), imu_name.c_str(),
                imu_params.frame_id.c_str(), imu_params.noise.enabled ? "enabled" : "disabled", imu_params.noise.shaping_filter_name.c_str());
  }

  if (!param_loader_->loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] could not load all the IMU parameters", name_.c_str());
    return false;
  }

  if (!static_tfs.empty()) {
    getStaticTfBroadcaster()->sendTransform(static_tfs);
  }

  return true;
}

//}

/* loadImuNoiseParams() //{ */

/**
 * @param key_prefix for the main IMU (defaults == nullopt): a key under "vehicle_defaults/", overridable by "<name>/",
 *                   for an additional IMU: the full key prefix
 * @param defaults   for the additional IMUs: the values used for the missing params
 */
ImuNoiseParams_t VehicleBase::loadImuNoiseParams(const std::string &key_prefix, const std::optional<ImuNoiseParams_t> &defaults) {

  ImuNoiseParams_t p;

  if (defaults) {

    param_loader_->loadParam(key_prefix + "enabled", p.enabled, defaults->enabled);
    param_loader_->loadParam(key_prefix + "shaping_filter", p.shaping_filter_name, defaults->shaping_filter_name);
    param_loader_->loadParam(key_prefix + "accel/bias", p.accel_bias, defaults->accel_bias);
    param_loader_->loadParam(key_prefix + "accel/stddev", p.accel_stddev, defaults->accel_stddev);
    param_loader_->loadParam(key_prefix + "gyro/bias", p.gyro_bias, defaults->gyro_bias);
    param_loader_->loadParam(key_prefix + "gyro/stddev", p.gyro_stddev, defaults->gyro_stddev);
    param_loader_->loadParam(key_prefix + "gyro/separate_z_bias/enabled", p.gyro_separate_z_bias, defaults->gyro_separate_z_bias);
    param_loader_->loadParam(key_prefix + "gyro/separate_z_bias/bias", p.gyro_z_bias, defaults->gyro_z_bias);

  } else {

    // the legacy (MRS Multirotor Simulator) keys are the same, but global
    for (const auto &[key, ptr] :
         std::vector<std::pair<std::string, bool *>>{{"enabled", &p.enabled}, {"gyro/separate_z_bias/enabled", &p.gyro_separate_z_bias}}) {
      loadVehicleParam(key_prefix + key, *ptr, key_prefix + key);
    }

    loadVehicleParam(key_prefix + "shaping_filter", p.shaping_filter_name, key_prefix + "shaping_filter");

    for (const auto &[key, ptr] : std::vector<std::pair<std::string, double *>>{{"accel/bias", &p.accel_bias},
                                                                                {"accel/stddev", &p.accel_stddev},
                                                                                {"gyro/bias", &p.gyro_bias},
                                                                                {"gyro/stddev", &p.gyro_stddev},
                                                                                {"gyro/separate_z_bias/bias", &p.gyro_z_bias}}) {
      loadVehicleParam(key_prefix + key, *ptr, key_prefix + key);
    }
  }

  if (p.accel_stddev < 0.0 || p.gyro_stddev < 0.0) {
    throw std::runtime_error("[" + name_ + "] '" + key_prefix + "': the noise stddev has to be >= 0");
  }

  return p;
}

//}

/* getStaticTfBroadcaster() //{ */

std::shared_ptr<tf2_ros::StaticTransformBroadcaster> VehicleBase::getStaticTfBroadcaster() {

  if (!static_tf_broadcaster_) {
    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);
  }

  return static_tf_broadcaster_;
}

//}

} // namespace mrs_dynamics_simulator
