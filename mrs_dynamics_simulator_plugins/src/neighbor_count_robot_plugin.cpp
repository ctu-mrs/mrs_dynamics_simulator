/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_dynamics_simulator/robot_plugin.h>

#include <map>

//}

namespace mrs_dynamics_simulator_plugins
{

/* class NeighborCountRobotPlugin //{ */

/**
 * @brief Purely observational plugin, works with any robot type. Logs how many robots (per type) are in the shared neighborhood.
 */
class NeighborCountRobotPlugin : public mrs_dynamics_simulator::RobotPlugin {

public:
  bool initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<mrs_dynamics_simulator::RobotPluginCommonHandlers_t> common_handlers,
                  std::shared_ptr<mrs_dynamics_simulator::RobotPluginPrivateHandlers_t> private_handlers) override;

  void update(const double dt, const rclcpp::Time &sim_time, const std::vector<mrs_dynamics_simulator::RobotPluginNeighborState_t> &neighbors) override;

private:
  rclcpp::Node::SharedPtr node_;
  std::string             robot_name_;

  // not RCLCPP_INFO_THROTTLE: its "last logged" state is a static per call site, shared
  // by every instance of this plugin, so it'd throttle across all the robots combined
  std::optional<rclcpp::Time> last_log_time_;
  static constexpr double     LOG_PERIOD = 1.0; // [s]
};

//}

/* initialize() //{ */

bool NeighborCountRobotPlugin::initialize(const rclcpp::Node::SharedPtr                                                        &node,
                                          [[maybe_unused]] std::shared_ptr<mrs_dynamics_simulator::RobotPluginCommonHandlers_t> common_handlers,
                                          std::shared_ptr<mrs_dynamics_simulator::RobotPluginPrivateHandlers_t>                 private_handlers) {

  node_       = node;
  robot_name_ = private_handlers->robot_name;

  RCLCPP_INFO(node_->get_logger(), "[NeighborCountRobotPlugin]: '%s' (%s) initialized", robot_name_.c_str(), private_handlers->robot->getType().c_str());

  return true;
}

//}

/* update() //{ */

void NeighborCountRobotPlugin::update([[maybe_unused]] const double dt, const rclcpp::Time &sim_time,
                                      const std::vector<mrs_dynamics_simulator::RobotPluginNeighborState_t> &neighbors) {

  if (last_log_time_ && (sim_time - *last_log_time_).seconds() < LOG_PERIOD) {
    return;
  }

  last_log_time_ = sim_time;

  std::map<std::string, int> per_type;

  for (const auto &neighbor : neighbors) {
    per_type[neighbor.type]++;
  }

  std::string summary;

  for (const auto &[type, count] : per_type) {
    summary += (summary.empty() ? "" : ", ") + std::to_string(count) + "x " + type;
  }

  RCLCPP_INFO(node_->get_logger(), "[NeighborCountRobotPlugin]: '%s' has %zu robot(s) in its neighborhood%s%s", robot_name_.c_str(), neighbors.size(),
              summary.empty() ? "" : ": ", summary.c_str());
}

//}

} // namespace mrs_dynamics_simulator_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_dynamics_simulator_plugins::NeighborCountRobotPlugin, mrs_dynamics_simulator::RobotPlugin)
