/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/dynparam_mgr.h>
#include <mrs_lib/mutex.h>

#include <mrs_dynamics_simulator/world_plugin.h>

#include <random>

//}

namespace mrs_dynamics_simulator_plugins
{

/* class RandomizePositionWorldPlugin //{ */

/**
 * @brief Randomizes the positions and headings of all the robots within a bounding box, triggered via dynamic reconfigure.
 *
 * The altitude is randomized only for the multirotors, which can hover in place. The other robots
 * keep their current height, so that, e.g., boats stay on the water surface.
 */
class RandomizePositionWorldPlugin : public mrs_dynamics_simulator::WorldPlugin {

public:
  bool initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<mrs_dynamics_simulator::WorldPluginCommonHandlers_t> common_handlers,
                  std::shared_ptr<mrs_dynamics_simulator::WorldPluginPrivateHandlers_t> private_handlers) override;

  void update(const double dt, const rclcpp::Time &sim_time, mrs_dynamics_simulator::Environment &env) override;

private:
  rclcpp::Node::SharedPtr                                              node_;
  std::shared_ptr<mrs_dynamics_simulator::WorldPluginCommonHandlers_t> common_handlers_;

  std::mt19937 gen_{std::random_device{}()};

  double randd(const double from, const double to);

  // | --------------------- dynamic params --------------------- |

  std::shared_ptr<mrs_lib::DynparamMgr> dynparam_mgr_;
  std::mutex                            mutex_drs_params_;

  struct drs_params_t
  {
    double bounds_x = 50.0;
    double bounds_y = 50.0;
    double bounds_z = 50.0;
    bool   trigger  = false;
  };

  drs_params_t drs_params_;

  std::atomic<bool> trigger_requested_ = false;

  void callbackTrigger(const bool &value);
};

//}

/* initialize() //{ */

bool RandomizePositionWorldPlugin::initialize(const rclcpp::Node::SharedPtr                                        &node,
                                              std::shared_ptr<mrs_dynamics_simulator::WorldPluginCommonHandlers_t>  common_handlers,
                                              std::shared_ptr<mrs_dynamics_simulator::WorldPluginPrivateHandlers_t> private_handlers) {

  node_            = node;
  common_handlers_ = common_handlers;

  private_handlers->param_loader->loadParam("bounds/x", drs_params_.bounds_x, drs_params_.bounds_x);
  private_handlers->param_loader->loadParam("bounds/y", drs_params_.bounds_y, drs_params_.bounds_y);
  private_handlers->param_loader->loadParam("bounds/z", drs_params_.bounds_z, drs_params_.bounds_z);

  dynparam_mgr_ = std::make_shared<mrs_lib::DynparamMgr>(node_, mutex_drs_params_);

  dynparam_mgr_->register_param("dynamic/trigger", &drs_params_.trigger, false,
                                (std::function<void(const bool &)>)std::bind(&RandomizePositionWorldPlugin::callbackTrigger, this, std::placeholders::_1));

  if (!private_handlers->param_loader->loadedSuccessfully() || !dynparam_mgr_->loaded_successfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[RandomizePositionWorldPlugin]: could not load all parameters!");
    return false;
  }

  RCLCPP_INFO(node_->get_logger(), "[RandomizePositionWorldPlugin]: initialized, bounds = [%.1f, %.1f, %.1f] m", drs_params_.bounds_x, drs_params_.bounds_y,
              drs_params_.bounds_z);

  return true;
}

//}

/* update() //{ */

void RandomizePositionWorldPlugin::update([[maybe_unused]] const double dt, [[maybe_unused]] const rclcpp::Time &sim_time,
                                          [[maybe_unused]] mrs_dynamics_simulator::Environment &env) {

  if (!trigger_requested_.exchange(false)) {
    return;
  }

  auto drs_params = mrs_lib::get_mutexed(mutex_drs_params_, drs_params_);

  for (const auto &robot : common_handlers_->vehicles) {

    mrs_dynamics_simulator::RigidBodyState state = robot->getState();

    state.position(0) = randd(-drs_params.bounds_x, drs_params.bounds_x);
    state.position(1) = randd(-drs_params.bounds_y, drs_params.bounds_y);

    if (robot->getType() == "multirotor") {
      state.position(2) = randd(0, drs_params.bounds_z);
    }

    state.orientation      = Eigen::AngleAxisd(randd(-M_PI, M_PI), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    state.velocity         = Eigen::Vector3d::Zero();
    state.angular_velocity = Eigen::Vector3d::Zero();

    robot->setState(state);

    RCLCPP_INFO(node_->get_logger(), "[RandomizePositionWorldPlugin]: '%s' randomized to [%.1f, %.1f, %.1f]", robot->getName().c_str(), state.position(0),
                state.position(1), state.position(2));
  }

  // untick the checkbox itself so it can be ticked again without manually unticking first
  mrs_lib::set_mutexed(mutex_drs_params_, false, drs_params_.trigger);
  dynparam_mgr_->update_to_ros();
}

//}

/* callbackTrigger() //{ */

void RandomizePositionWorldPlugin::callbackTrigger(const bool &value) {

  if (value) {
    trigger_requested_ = true;
  }
}

//}

/* randd() //{ */

double RandomizePositionWorldPlugin::randd(const double from, const double to) {
  return std::uniform_real_distribution<double>(from, to)(gen_);
}

//}

} // namespace mrs_dynamics_simulator_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_dynamics_simulator_plugins::RandomizePositionWorldPlugin, mrs_dynamics_simulator::WorldPlugin)
