/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <map>

#include <rosgraph_msgs/msg/clock.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/publisher_handler.h>
#include <mrs_lib/dynparam_mgr.h>
#include <mrs_lib/node.h>
#include <mrs_lib/mutex.h>
#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/transform_broadcaster.h>

#include <pluginlib/class_loader.hpp>

#include <Eigen/Dense>

#include <unordered_map>
#include <vector>

#include <mrs_dynamics_simulator/vehicle.h>
#include <mrs_dynamics_simulator/world_plugin.h>
#include <mrs_dynamics_simulator/robot_plugin.h>
#include <mrs_dynamics_simulator/legacy_params.h>

using namespace std::chrono_literals;

//}

namespace mrs_dynamics_simulator
{

/* class DynamicsSimulator //{ */

class DynamicsSimulator : public mrs_lib::Node {

public:
  DynamicsSimulator(rclcpp::NodeOptions options);

private:
  rclcpp::CallbackGroup::SharedPtr cbgrp_main_;
  rclcpp::CallbackGroup::SharedPtr cbgrp_status_;

  void initialize();

  rclcpp::Node::SharedPtr  node_;
  rclcpp::Clock::SharedPtr clock_;
  std::atomic<bool>        is_initialized_ = false;

  std::shared_ptr<mrs_lib::ParamLoader> param_loader_;

  // | ------------------------- params ------------------------- |

  double _simulation_rate_;
  double _clock_rate_;

  rclcpp::Time sim_time_;
  rclcpp::Time last_step_time_;
  std::mutex   mutex_sim_time_;

  std::string _world_frame_name_;

  // | ------------------------- timers ------------------------- |

  rclcpp::TimerBase::SharedPtr timer_main_;
  void                         timerMain();

  rclcpp::TimerBase::SharedPtr timer_status_;
  void                         timerStatus();

  double       actual_rtf_ = 1.0;
  rclcpp::Time last_sim_time_status_;

  // | ----------------------- publishers ----------------------- |

  mrs_lib::PublisherHandler<rosgraph_msgs::msg::Clock>            ph_clock_;
  mrs_lib::PublisherHandler<geometry_msgs::msg::PoseArray>        ph_poses_;
  mrs_lib::PublisherHandler<visualization_msgs::msg::MarkerArray> ph_markers_;

  void publishPoses(const rclcpp::Time &sim_time);
  void publishMarkers(const rclcpp::Time &sim_time);

  int markers_counter_ = 0;

  std::shared_ptr<mrs_lib::TransformBroadcaster> tf_broadcaster_;

  // | ------------------------ environment ----------------------- |

  Environment environment_;

  bool loadEnvironment(void);

  // | ------------------------- vehicles ------------------------- |

  std::unique_ptr<pluginlib::ClassLoader<Vehicle>> vehicle_loader_;
  std::vector<std::shared_ptr<Vehicle>>            vehicles_;

  void handleCollisions(void);

  // | --------------------- dynamic params --------------------- |

  std::shared_ptr<mrs_lib::DynparamMgr> dynparam_mgr_;

  struct drs_params
  {
    double realtime_factor     = 1.0;
    bool   paused              = false;
    bool   collisions_enabled  = false;
    bool   collisions_crash    = false;
    double collisions_rebounce = 1.0;
    double wind_x              = 0.0;
    double wind_y              = 0.0;
    double wind_z              = 0.0;

    double robot_plugin_neighbor_radius = 10.0;
  };

  void callbackRealtimeFactor(const double &param_value);
  void callbackPause(const bool &param_value);

  drs_params drs_params_;
  std::mutex mutex_drs_params_;

  // | ------------------------- plugins ------------------------- |

  std::unique_ptr<pluginlib::ClassLoader<WorldPlugin>> world_plugin_loader_;
  std::vector<std::shared_ptr<WorldPlugin>>            world_plugins_;

  std::unique_ptr<pluginlib::ClassLoader<RobotPlugin>>   robot_plugin_loader_;
  std::vector<std::vector<std::shared_ptr<RobotPlugin>>> robot_plugins_; // [vehicle index][plugin]
  bool                                                   any_robot_plugins_ = false;

  void loadRobotPlugins(void);
  void updateRobotPlugins(const double dt, const rclcpp::Time &sim_time);

  double getRobotPluginNeighborRadius(void);
};

//}

/* DynamicsSimulator::DynamicsSimulator() //{ */

DynamicsSimulator::DynamicsSimulator(rclcpp::NodeOptions options) : mrs_lib::Node("dynamics_simulator", options) {

  this->initialize();
}

//}

/* initialize() //{ */

void DynamicsSimulator::initialize() {

  node_  = this_node_ptr();
  clock_ = node_->get_clock();

  RCLCPP_INFO(node_->get_logger(), "initializing");

  cbgrp_main_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbgrp_status_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  param_loader_ = std::make_shared<mrs_lib::ParamLoader>(node_, node_->get_name());

  dynparam_mgr_ = std::make_shared<mrs_lib::DynparamMgr>(node_, mutex_drs_params_);

  // | ----------------------- load files ----------------------- |

  // the custom config goes first, so it overrides all the other configs

  std::string custom_config_path;
  param_loader_->loadParam("custom_config", custom_config_path);

  if (custom_config_path != "") {
    RCLCPP_INFO(node_->get_logger(), "loading custom config '%s'", custom_config_path.c_str());
    param_loader_->addYamlFile(custom_config_path);
  }

  std::vector<std::string> config_files;
  param_loader_->loadParam("simulator_configs", config_files);

  for (auto config_file : config_files) {
    RCLCPP_INFO(node_->get_logger(), "loading config file '%s'", config_file.c_str());
    param_loader_->addYamlFile(config_file);
  }

  dynparam_mgr_->get_param_provider().copyYamls(param_loader_->getParamProvider());

  // | ----------------------- load params ---------------------- |

  param_loader_->loadParam("simulation_rate", _simulation_rate_);
  param_loader_->loadParam("clock_rate", _clock_rate_);
  param_loader_->loadParam("frames/world/name", _world_frame_name_);

  dynparam_mgr_->register_param("dynamic/realtime_factor", &drs_params_.realtime_factor, mrs_lib::DynparamMgr::range_t<double>(0.01, 10),
                                (std::function<void(const double &)>)std::bind(&DynamicsSimulator::callbackRealtimeFactor, this, std::placeholders::_1));

  dynparam_mgr_->register_param("dynamic/paused", &drs_params_.paused, false,
                                (std::function<void(const bool &)>)std::bind(&DynamicsSimulator::callbackPause, this, std::placeholders::_1));

  dynparam_mgr_->register_param("dynamic/collisions/enabled", &drs_params_.collisions_enabled);
  dynparam_mgr_->register_param("dynamic/collisions/crash", &drs_params_.collisions_crash);
  dynparam_mgr_->register_param("dynamic/collisions/rebounce", &drs_params_.collisions_rebounce, mrs_lib::DynparamMgr::range_t<double>(0.1, 1000));

  dynparam_mgr_->register_param("dynamic/wind/x", &drs_params_.wind_x, mrs_lib::DynparamMgr::range_t<double>(-50.0, 50.0));
  dynparam_mgr_->register_param("dynamic/wind/y", &drs_params_.wind_y, mrs_lib::DynparamMgr::range_t<double>(-50.0, 50.0));
  dynparam_mgr_->register_param("dynamic/wind/z", &drs_params_.wind_z, mrs_lib::DynparamMgr::range_t<double>(-50.0, 50.0));

  dynparam_mgr_->register_param("dynamic/robot_plugins/neighbor_radius", &drs_params_.robot_plugin_neighbor_radius,
                                mrs_lib::DynparamMgr::range_t<double>(0.0, 10000.0));

  // pushed to ROS once the timers exist, as it triggers the dynparam callbacks
  const bool legacy_neighbor_radius = loadLegacyParam(*param_loader_, node_->get_logger(), "dynamic/uav_plugins/neighbor_radius",
                                                      drs_params_.robot_plugin_neighbor_radius, "dynamic/robot_plugins/neighbor_radius");

  bool sim_time_from_wall_time;
  param_loader_->loadParam("sim_time_from_wall_time", sim_time_from_wall_time);

  if (sim_time_from_wall_time) {
    sim_time_       = clock_->now();
    last_step_time_ = clock_->now();
  } else {
    sim_time_       = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_step_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  }

  last_sim_time_status_ = sim_time_;

  if (!loadEnvironment()) {
    throw std::runtime_error("could not load the environment");
  }

  if (!param_loader_->loadedSuccessfully() || !dynparam_mgr_->loaded_successfully()) {
    RCLCPP_ERROR(node_->get_logger(), "could not load all parameters!");
    throw std::runtime_error("could not load all parameters");
  }

  if (_clock_rate_ < _simulation_rate_) {
    RCLCPP_ERROR(node_->get_logger(), "clock_rate (%.2f Hz) should be higher than simulation rate (%.2f Hz)!", _clock_rate_, _simulation_rate_);
    throw std::runtime_error("clock_rate < simulation_rate");
  }

  tf_broadcaster_ = std::make_shared<mrs_lib::TransformBroadcaster>(node_);

  // | --------------------- load the vehicles -------------------- |

  vehicle_loader_ = std::make_unique<pluginlib::ClassLoader<Vehicle>>("mrs_dynamics_simulator", "mrs_dynamics_simulator::Vehicle");

  auto vehicle_common_handlers = std::make_shared<VehicleCommonHandlers_t>();

  vehicle_common_handlers->node                  = node_;
  vehicle_common_handlers->transform_broadcaster = tf_broadcaster_;
  vehicle_common_handlers->world_frame           = _world_frame_name_;
  vehicle_common_handlers->imu_shaping_filters   = std::make_shared<ImuShapingFilters>(node_, *param_loader_);

  std::vector<std::string> vehicle_names;

  // legacy: "uav_names" can only come from the user's config, so it wins over the default "vehicle_names"
  if (!loadLegacyParam(*param_loader_, node_->get_logger(), "uav_names", vehicle_names, "vehicle_names")) {
    param_loader_->loadParam("vehicle_names", vehicle_names);
  }

  for (const auto &vehicle_name : vehicle_names) {

    std::string plugin_address;
    std::string model;

    // legacy: "<uav_name>/type" is the model of a multirotor
    if (loadLegacyParam(*param_loader_, node_->get_logger(), vehicle_name + "/type", model, vehicle_name + "/model",
                        std::pair<std::string, std::string>("<uav_name>/type", "<vehicle_name>/model"))) {
      param_loader_->loadParam(vehicle_name + "/plugin", plugin_address, std::string("mrs_dynamics_simulator_vehicles::Multirotor"));
    } else {
      param_loader_->loadParam(vehicle_name + "/plugin", plugin_address);
      param_loader_->loadParam(vehicle_name + "/model", model);
    }

    if (!param_loader_->loadedSuccessfully()) {
      throw std::runtime_error("[" + vehicle_name + "] missing '" + vehicle_name + "/plugin' or '" + vehicle_name + "/model'");
    }

    RCLCPP_INFO(node_->get_logger(), "[%s] loading the vehicle plugin '%s' with the model '%s'", vehicle_name.c_str(), plugin_address.c_str(), model.c_str());

    std::shared_ptr<Vehicle> vehicle;

    try {
      vehicle = vehicle_loader_->createSharedInstance(plugin_address);
    }
    catch (pluginlib::PluginlibException &ex) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] could not load the vehicle plugin '%s': %s", vehicle_name.c_str(), plugin_address.c_str(), ex.what());
      throw std::runtime_error("[" + vehicle_name + "] could not load the vehicle plugin '" + plugin_address + "': " + ex.what());
    }

    auto private_handlers = std::make_shared<VehiclePrivateHandlers_t>();

    private_handlers->name                = vehicle_name;
    private_handlers->model               = model;
    private_handlers->parent_param_loader = param_loader_;

    if (!vehicle->initialize(vehicle_common_handlers, private_handlers)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] failed to initialize the vehicle", vehicle_name.c_str());
      throw std::runtime_error("[" + vehicle_name + "] failed to initialize the vehicle");
    }

    vehicles_.push_back(vehicle);
  }

  RCLCPP_INFO(node_->get_logger(), "all %d vehicles initialized", int(vehicles_.size()));

  // | -------------------- load world plugins ------------------- |

  std::vector<std::string> world_plugin_names;
  param_loader_->loadParam("world_plugins", world_plugin_names, std::vector<std::string>());

  if (!world_plugin_names.empty()) {

    world_plugin_loader_ = std::make_unique<pluginlib::ClassLoader<WorldPlugin>>("mrs_dynamics_simulator", "mrs_dynamics_simulator::WorldPlugin");

    auto world_plugin_common_handlers = std::make_shared<WorldPluginCommonHandlers_t>();

    world_plugin_common_handlers->node     = node_;
    world_plugin_common_handlers->vehicles = vehicles_;

    for (const auto &world_plugin_name : world_plugin_names) {

      std::string world_plugin_address;
      param_loader_->loadParam(world_plugin_name + "/address", world_plugin_address);

      if (world_plugin_address.starts_with("mrs_multirotor_simulator_plugins::")) {
        warnLegacyParam(node_->get_logger(), world_plugin_address, "mrs_dynamics_simulator_plugins::" + legacyPluginClassName(world_plugin_address));
      }

      std::shared_ptr<WorldPlugin> world_plugin;

      try {
        RCLCPP_INFO(node_->get_logger(), "loading the world plugin '%s'", world_plugin_address.c_str());
        world_plugin = world_plugin_loader_->createSharedInstance(world_plugin_address);
      }
      catch (pluginlib::PluginlibException &ex) {
        RCLCPP_ERROR(node_->get_logger(), "could not load the world plugin '%s': %s", world_plugin_address.c_str(), ex.what());
        throw std::runtime_error("could not load the world plugin '" + world_plugin_address + "': " + ex.what());
      }

      rclcpp::Node::SharedPtr world_plugin_node = node_->create_sub_node("world_plugin")->create_sub_node(world_plugin_name);

      auto world_plugin_private_handlers = std::make_shared<WorldPluginPrivateHandlers_t>();

      world_plugin_private_handlers->param_loader = std::make_unique<mrs_lib::ParamLoader>(world_plugin_node, world_plugin_name);
      world_plugin_private_handlers->param_loader->copyYamls(*param_loader_);
      world_plugin_private_handlers->parent_param_loader = param_loader_;
      world_plugin_private_handlers->runtime_name        = world_plugin_name;

      if (!world_plugin->initialize(world_plugin_node, world_plugin_common_handlers, world_plugin_private_handlers)) {
        RCLCPP_ERROR(node_->get_logger(), "failed to initialize the world plugin '%s'", world_plugin_address.c_str());
        throw std::runtime_error("failed to initialize the world plugin '" + world_plugin_address + "'");
      }

      world_plugins_.push_back(world_plugin);
    }
  }

  // | -------------------- load robot plugins ------------------- |

  loadRobotPlugins();

  // | ----------------------- publishers ----------------------- |

  ph_clock_   = mrs_lib::PublisherHandler<rosgraph_msgs::msg::Clock>(node_, "~/clock_out");
  ph_poses_   = mrs_lib::PublisherHandler<geometry_msgs::msg::PoseArray>(node_, "~/vehicle_poses_out");
  ph_markers_ = mrs_lib::PublisherHandler<visualization_msgs::msg::MarkerArray>(node_, "~/markers_out");

  // | ------------------------- timers ------------------------- |

  timer_main_ = node_->create_wall_timer(std::chrono::duration<double>(1.0 / (_clock_rate_ * drs_params_.realtime_factor)),
                                         std::bind(&DynamicsSimulator::timerMain, this), cbgrp_main_);

  timer_status_ = node_->create_wall_timer(std::chrono::duration<double>(1.0), std::bind(&DynamicsSimulator::timerStatus, this), cbgrp_status_);

  if (legacy_neighbor_radius) {
    dynparam_mgr_->update_to_ros();
  }

  is_initialized_ = true;

  RCLCPP_INFO(node_->get_logger(), "initialized");
}

//}

/* loadEnvironment() //{ */

bool DynamicsSimulator::loadEnvironment(void) {

  param_loader_->loadParam("environment/g", environment_.g);
  param_loader_->loadParam("environment/air_density", environment_.air_density);
  param_loader_->loadParam("environment/water_density", environment_.water_density);
  param_loader_->loadParam("environment/ground_z", environment_.ground_z);

  loadLegacyParam(*param_loader_, node_->get_logger(), "g", environment_.g, "environment/g");
  loadLegacyParam(*param_loader_, node_->get_logger(), "ground/z", environment_.ground_z, "environment/ground_z");
  param_loader_->loadMatrixStatic("environment/current", environment_.current);

  std::vector<std::string> water_body_names;
  param_loader_->loadParam("environment/water_bodies", water_body_names, std::vector<std::string>());

  for (const auto &name : water_body_names) {

    const std::string prefix = "environment/water_body/" + name + "/";

    WaterBody wb;

    param_loader_->loadParam(prefix + "x_min", wb.x_min);
    param_loader_->loadParam(prefix + "x_max", wb.x_max);
    param_loader_->loadParam(prefix + "y_min", wb.y_min);
    param_loader_->loadParam(prefix + "y_max", wb.y_max);
    param_loader_->loadParam(prefix + "surface_z", wb.surface_z);
    param_loader_->loadParam(prefix + "bottom_z", wb.bottom_z);

    if (wb.x_min >= wb.x_max || wb.y_min >= wb.y_max || wb.bottom_z >= wb.surface_z) {
      RCLCPP_ERROR(node_->get_logger(), "the water body '%s' has an invalid extent", name.c_str());
      return false;
    }

    environment_.water_bodies.push_back(wb);
  }

  return param_loader_->loadedSuccessfully();
}

//}

// | ------------------------- timers ------------------------- |

/* timerMain() //{ */

void DynamicsSimulator::timerMain() {

  if (!is_initialized_) {
    return;
  }

  const double simulation_step_size = 1.0 / _simulation_rate_;
  const double clock_step_size      = 1.0 / _clock_rate_;

  auto sim_time = mrs_lib::get_mutexed(mutex_sim_time_, sim_time_);

  sim_time = sim_time + rclcpp::Duration(std::chrono::duration<double>(clock_step_size));

  mrs_lib::set_mutexed(mutex_sim_time_, sim_time, sim_time_);

  const double dt_since_last_step = (sim_time - last_step_time_).seconds();

  if (dt_since_last_step >= simulation_step_size) {

    {
      auto drs_params = mrs_lib::get_mutexed(mutex_drs_params_, drs_params_);

      environment_.wind = Eigen::Vector3d(drs_params.wind_x, drs_params.wind_y, drs_params.wind_z);
    }

    for (auto &world_plugin : world_plugins_) {
      world_plugin->update(dt_since_last_step, sim_time, environment_);
    }

    if (any_robot_plugins_) {
      updateRobotPlugins(dt_since_last_step, sim_time);
    }

    for (auto &vehicle : vehicles_) {
      vehicle->update(dt_since_last_step, sim_time, environment_);
    }

    handleCollisions();

    publishPoses(sim_time);

    // the markers do not need the full rate
    if (markers_counter_++ % std::max(1, int(_simulation_rate_ / 10.0)) == 0) {
      publishMarkers(sim_time);
    }

    last_step_time_ = sim_time;
  }

  rosgraph_msgs::msg::Clock ros_time;

  ros_time.clock = sim_time;

  ph_clock_.publish(ros_time);
}

//}

/* timerStatus() //{ */

void DynamicsSimulator::timerStatus() {

  if (!is_initialized_) {
    return;
  }

  auto sim_time   = mrs_lib::get_mutexed(mutex_sim_time_, sim_time_);
  auto drs_params = mrs_lib::get_mutexed(mutex_drs_params_, drs_params_);

  const double last_sec_rtf = (sim_time - last_sim_time_status_).seconds() / 1.0;

  last_sim_time_status_ = sim_time;

  actual_rtf_ = 0.9 * actual_rtf_ + 0.1 * last_sec_rtf;

  RCLCPP_INFO(node_->get_logger(), "%s, %d vehicles, desired RTF = %.2f, actual RTF = %.2f", drs_params.paused ? "paused" : "running", int(vehicles_.size()),
              drs_params.realtime_factor, actual_rtf_);
}

//}

// | ------------------- dynamic param callbacks ----------------- |

/* callbackRealtimeFactor() //{ */

void DynamicsSimulator::callbackRealtimeFactor(const double &param_value) {

  if (!timer_main_) {
    return;
  }

  timer_main_->cancel();

  timer_main_ =
      node_->create_wall_timer(std::chrono::duration<double>(1.0 / (_clock_rate_ * param_value)), std::bind(&DynamicsSimulator::timerMain, this), cbgrp_main_);

  RCLCPP_INFO(node_->get_logger(), "desired realtime factor updated to %.3f", param_value);
}

//}

/* callbackPause() //{ */

void DynamicsSimulator::callbackPause(const bool &param_value) {

  if (!timer_main_ || !timer_status_) {
    return;
  }

  if (param_value) {

    timer_main_->cancel();
    timer_status_->cancel();

    RCLCPP_INFO(node_->get_logger(), "paused");

  } else {

    timer_main_ = node_->create_wall_timer(std::chrono::duration<double>(1.0 / (_clock_rate_ * drs_params_.realtime_factor)),
                                           std::bind(&DynamicsSimulator::timerMain, this), cbgrp_main_);

    timer_status_ = node_->create_wall_timer(std::chrono::duration<double>(1.0), std::bind(&DynamicsSimulator::timerStatus, this), cbgrp_status_);

    RCLCPP_INFO(node_->get_logger(), "unpaused");
  }
}

//}

// | ------------------------- routines ------------------------- |

/* loadRobotPlugins() //{ */

/**
 * @brief loads the plugins listed in "<vehicle_name>/plugins", each needs "<plugin_name>/address"
 */
void DynamicsSimulator::loadRobotPlugins(void) {

  robot_plugins_.resize(vehicles_.size());

  auto common_handlers = std::make_shared<RobotPluginCommonHandlers_t>();

  common_handlers->node              = node_;
  common_handlers->getNeighborRadius = std::bind(&DynamicsSimulator::getRobotPluginNeighborRadius, this);

  // the same plugin can be attached to multiple robots, but the param loader refuses to load a param twice
  std::map<std::string, std::string> addresses;

  for (size_t i = 0; i < vehicles_.size(); i++) {

    const std::string robot_name = vehicles_[i]->getName();

    std::vector<std::string> plugin_names;
    param_loader_->loadParam(robot_name + "/plugins", plugin_names, std::vector<std::string>());

    for (const auto &plugin_name : plugin_names) {

      if (!addresses.contains(plugin_name)) {

        std::string address;
        param_loader_->loadParam(plugin_name + "/address", address);

        if (!param_loader_->loadedSuccessfully()) {
          throw std::runtime_error("[" + robot_name + "] missing '" + plugin_name + "/address' for the robot plugin '" + plugin_name + "'");
        }

        addresses[plugin_name] = address;
      }

      const std::string &address = addresses.at(plugin_name);

      if (!robot_plugin_loader_) {
        robot_plugin_loader_ = std::make_unique<pluginlib::ClassLoader<RobotPlugin>>("mrs_dynamics_simulator", "mrs_dynamics_simulator::RobotPlugin");
      }

      std::shared_ptr<RobotPlugin> plugin;

      try {
        RCLCPP_INFO(node_->get_logger(), "[%s] loading the robot plugin '%s' ('%s')", robot_name.c_str(), plugin_name.c_str(), address.c_str());
        plugin = robot_plugin_loader_->createSharedInstance(address);
      }
      catch (pluginlib::PluginlibException &ex) {
        RCLCPP_ERROR(node_->get_logger(), "[%s] could not load the robot plugin '%s': %s", robot_name.c_str(), address.c_str(), ex.what());
        throw std::runtime_error("[" + robot_name + "] could not load the robot plugin '" + address + "': " + ex.what());
      }

      // the params are under "robot_plugin/<robot_name>/<plugin_name>/..."
      std::string params_namespace = "robot_plugin";

      // legacy: the plugins of the MRS Multirotor Simulator (aliased by mrs_dynamics_simulator_plugins) have their params under "uav_plugin/..."
      if (address.starts_with("mrs_multirotor_simulator_plugins::")) {
        params_namespace = "uav_plugin";
        warnLegacyParam(node_->get_logger(), "uav_plugin/<uav_name>/<plugin_name>", "robot_plugin/<robot_name>/<plugin_name>");
        warnLegacyParam(node_->get_logger(), address, "mrs_dynamics_simulator_plugins::" + legacyPluginClassName(address));
      }

      rclcpp::Node::SharedPtr plugin_node = node_->create_sub_node(params_namespace)->create_sub_node(robot_name)->create_sub_node(plugin_name);

      auto private_handlers = std::make_shared<RobotPluginPrivateHandlers_t>();

      private_handlers->param_loader = std::make_unique<mrs_lib::ParamLoader>(plugin_node, robot_name + "_" + plugin_name);
      private_handlers->param_loader->copyYamls(*param_loader_);
      private_handlers->parent_param_loader = param_loader_;
      private_handlers->robot_name          = robot_name;
      private_handlers->runtime_name        = plugin_name;
      private_handlers->robot               = vehicles_[i];

      if (!plugin->initialize(plugin_node, common_handlers, private_handlers)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s] failed to initialize the robot plugin '%s'", robot_name.c_str(), address.c_str());
        throw std::runtime_error("[" + robot_name + "] failed to initialize the robot plugin '" + address + "'");
      }

      robot_plugins_[i].push_back(plugin);
      any_robot_plugins_ = true;
    }
  }
}

//}

/* updateRobotPlugins() //{ */

void DynamicsSimulator::updateRobotPlugins(const double dt, const rclcpp::Time &sim_time) {

  // snapshot taken before any robot steps, so the plugins see an order-independent view
  std::vector<RobotPluginNeighborState_t> snapshot;
  snapshot.reserve(vehicles_.size());

  for (auto &vehicle : vehicles_) {
    snapshot.push_back({vehicle->getName(), vehicle->getType(), vehicle->getState()});
  }

  const double radius = getRobotPluginNeighborRadius();

  for (size_t i = 0; i < vehicles_.size(); i++) {

    if (robot_plugins_[i].empty()) {
      continue;
    }

    std::vector<RobotPluginNeighborState_t> neighbors;

    for (size_t j = 0; j < snapshot.size(); j++) {
      if (j != i && (snapshot[j].state.position - snapshot[i].state.position).norm() <= radius) {
        neighbors.push_back(snapshot[j]);
      }
    }

    for (auto &plugin : robot_plugins_[i]) {
      plugin->update(dt, sim_time, neighbors);
    }
  }
}

//}

/* getRobotPluginNeighborRadius() //{ */

double DynamicsSimulator::getRobotPluginNeighborRadius(void) {

  std::scoped_lock lock(mutex_drs_params_);

  return drs_params_.robot_plugin_neighbor_radius;
}

//}

/* handleCollisions() //{ */

/**
 * @brief sphere-sphere collisions between all the vehicles, using a uniform spatial hash grid
 */
void DynamicsSimulator::handleCollisions(void) {

  auto drs_params = mrs_lib::get_mutexed(mutex_drs_params_, drs_params_);

  if (!(drs_params.collisions_crash || drs_params.collisions_enabled) || vehicles_.size() < 2) {
    return;
  }

  const size_t n = vehicles_.size();

  std::vector<RigidBodyState> states(n);
  std::vector<double>         radii(n);
  std::vector<double>         masses(n);

  double max_radius = 0;

  for (size_t i = 0; i < n; i++) {
    states[i]  = vehicles_[i]->getState();
    radii[i]   = vehicles_[i]->getCollisionRadius();
    masses[i]  = vehicles_[i]->getMass();
    max_radius = std::max(max_radius, radii[i]);
  }

  // | ---------------------- spatial hash ---------------------- |

  const double cell_size = std::max(2.0 * max_radius, 1e-3);

  auto cellOf = [&](const Eigen::Vector3d &p) { return Eigen::Vector3i((p / cell_size).array().floor().cast<int>()); };

  auto hashOf = [](const Eigen::Vector3i &c) { return (int64_t(c(0)) * 73856093) ^ (int64_t(c(1)) * 19349663) ^ (int64_t(c(2)) * 83492791); };

  std::unordered_map<int64_t, std::vector<size_t>> grid;

  for (size_t i = 0; i < n; i++) {
    grid[hashOf(cellOf(states[i].position))].push_back(i);
  }

  // | -------------------- pairwise checks -------------------- |

  std::vector<Eigen::Vector3d> forces(n, Eigen::Vector3d::Zero());

  for (size_t i = 0; i < n; i++) {

    const Eigen::Vector3i cell = cellOf(states[i].position);

    // two neighboring cells can share a hash, visit each bucket only once to not count a pair twice
    std::vector<int64_t> visited_buckets;

    for (int dx = -1; dx <= 1; dx++) {
      for (int dy = -1; dy <= 1; dy++) {
        for (int dz = -1; dz <= 1; dz++) {

          const int64_t hash = hashOf(cell + Eigen::Vector3i(dx, dy, dz));

          if (std::find(visited_buckets.begin(), visited_buckets.end(), hash) != visited_buckets.end()) {
            continue;
          }

          visited_buckets.push_back(hash);

          auto it = grid.find(hash);

          if (it == grid.end()) {
            continue;
          }

          for (const size_t j : it->second) {

            // each pair only once
            if (j <= i) {
              continue;
            }

            const Eigen::Vector3d rel_pos = states[i].position - states[j].position;
            const double          dist    = rel_pos.norm();

            if (dist >= radii[i] + radii[j]) {
              continue;
            }

            if (drs_params.collisions_crash) {

              for (const size_t k : {i, j}) {
                if (!vehicles_[k]->hasCrashed()) {
                  RCLCPP_WARN(node_->get_logger(), "'%s' crashed", vehicles_[k]->getName().c_str());
                  vehicles_[k]->crash();
                }
              }
            }

            if (drs_params.collisions_enabled) {

              const Eigen::Vector3d direction = dist > 1e-6 ? Eigen::Vector3d(rel_pos / dist) : Eigen::Vector3d::UnitZ();
              const double          reduced   = masses[i] * masses[j] / (masses[i] + masses[j]);

              forces[i] += drs_params.collisions_rebounce * reduced * direction;
              forces[j] -= drs_params.collisions_rebounce * reduced * direction;
            }
          }
        }
      }
    }
  }

  for (size_t i = 0; i < n; i++) {
    if (forces[i].norm() > 0) {
      vehicles_[i]->addExternalWrench(forces[i]);
    }
  }
}

//}

/* publishPoses() //{ */

void DynamicsSimulator::publishPoses(const rclcpp::Time &sim_time) {

  geometry_msgs::msg::PoseArray pose_array;

  pose_array.header.stamp    = sim_time;
  pose_array.header.frame_id = _world_frame_name_;

  for (auto &vehicle : vehicles_) {

    const auto state = vehicle->getState();

    geometry_msgs::msg::Pose pose;

    pose.position.x  = state.position(0);
    pose.position.y  = state.position(1);
    pose.position.z  = state.position(2);
    pose.orientation = mrs_lib::AttitudeConverter(state.orientation);

    pose_array.poses.push_back(pose);
  }

  ph_poses_.publish(pose_array);
}

//}

/* publishMarkers() //{ */

void DynamicsSimulator::publishMarkers(const rclcpp::Time &sim_time) {

  visualization_msgs::msg::MarkerArray markers;

  int id = 0;

  // | ------------------------- water -------------------------- |

  for (const auto &wb : environment_.water_bodies) {

    visualization_msgs::msg::Marker m;

    m.header.stamp    = sim_time;
    m.header.frame_id = _world_frame_name_;
    m.ns              = "water";
    m.id              = id++;
    m.type            = visualization_msgs::msg::Marker::CUBE;
    m.action          = visualization_msgs::msg::Marker::ADD;

    m.pose.position.x    = (wb.x_min + wb.x_max) / 2.0;
    m.pose.position.y    = (wb.y_min + wb.y_max) / 2.0;
    m.pose.position.z    = (wb.surface_z + wb.bottom_z) / 2.0;
    m.pose.orientation.w = 1.0;

    m.scale.x = wb.x_max - wb.x_min;
    m.scale.y = wb.y_max - wb.y_min;
    m.scale.z = wb.surface_z - wb.bottom_z;

    m.color.r = 0.1;
    m.color.g = 0.3;
    m.color.b = 0.8;
    m.color.a = 0.3;

    markers.markers.push_back(m);
  }

  // | ------------------------ vehicles ------------------------ |

  for (auto &vehicle : vehicles_) {

    const auto   state   = vehicle->getState();
    const double radius  = vehicle->getCollisionRadius();
    const bool   crashed = vehicle->hasCrashed();

    visualization_msgs::msg::Marker body;

    body.header.stamp    = sim_time;
    body.header.frame_id = _world_frame_name_;
    body.ns              = "vehicles";
    body.id              = id++;
    body.type            = visualization_msgs::msg::Marker::SPHERE;
    body.action          = visualization_msgs::msg::Marker::ADD;

    body.pose.position.x  = state.position(0);
    body.pose.position.y  = state.position(1);
    body.pose.position.z  = state.position(2);
    body.pose.orientation = mrs_lib::AttitudeConverter(state.orientation);

    body.scale.x = body.scale.y = body.scale.z = 2.0 * radius;

    body.color.r = crashed ? 1.0 : 0.2;
    body.color.g = crashed ? 0.0 : 0.8;
    body.color.b = 0.2;
    body.color.a = 0.4;

    markers.markers.push_back(body);

    visualization_msgs::msg::Marker label = body;

    label.ns              = "labels";
    label.id              = id++;
    label.type            = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.text            = vehicle->getName() + " (" + vehicle->getType() + ")";
    label.pose.position.z = state.position(2) + radius + 0.5;
    label.scale.x = label.scale.y = 0;
    label.scale.z                 = 0.5;
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0;

    markers.markers.push_back(label);
  }

  ph_markers_.publish(markers);
}

//}

} // namespace mrs_dynamics_simulator

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mrs_dynamics_simulator::DynamicsSimulator)
