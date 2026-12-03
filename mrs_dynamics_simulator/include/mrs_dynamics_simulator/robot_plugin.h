#ifndef MRS_DYNAMICS_SIMULATOR_ROBOT_PLUGIN_H
#define MRS_DYNAMICS_SIMULATOR_ROBOT_PLUGIN_H

/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/param_loader.h>

#include <mrs_dynamics_simulator/vehicle.h>

//}

namespace mrs_dynamics_simulator
{

/* struct RobotPluginNeighborState_t //{ */

/**
 * @brief Read-only snapshot of a neighboring robot's state. There is no control handle attached,
 *        i.e., a robot plugin cannot control any robot other than its own through this struct.
 */
struct RobotPluginNeighborState_t
{
  std::string    name;
  std::string    type; ///< Vehicle::getType(), e.g., "multirotor", "marine"
  RigidBodyState state;
};

//}

/* struct RobotPluginCommonHandlers_t //{ */

/**
 * @brief Handlers shared by all loaded robot plugins. Constructed once by the DynamicsSimulator node.
 */
struct RobotPluginCommonHandlers_t
{
  rclcpp::Node::SharedPtr node; ///< the parent simulator node

  /**
   * @brief returns the neighbor search radius, shared and dynamically-reconfigurable for all the robots
   */
  std::function<double(void)> getNeighborRadius;
};

//}

/* struct RobotPluginPrivateHandlers_t //{ */

/**
 * @brief Handlers provided individually to each robot plugin instance.
 */
struct RobotPluginPrivateHandlers_t
{
  std::unique_ptr<mrs_lib::ParamLoader> param_loader;        ///< this plugin's own scoped param loader
  std::shared_ptr<mrs_lib::ParamLoader> parent_param_loader; ///< the simulator's param loader, for copyYamls()
  std::string                           robot_name;
  std::string                           runtime_name; ///< the name under which this plugin was loaded for this robot

  /**
   * @brief this robot, with the API common to all the robot types (state, external wrench, crash, ...)
   *
   * For the type-specific API (e.g., setting the inputs), cast it to the vehicle type's class, e.g.,
   * std::dynamic_pointer_cast<mrs_dynamics_simulator_vehicles::Multirotor>(robot), see the headers of
   * mrs_dynamics_simulator_vehicles. The type-specific inputs set by a plugin reset the robot's input timeout.
   */
  std::shared_ptr<Vehicle> robot;
};

//}

/* class RobotPlugin //{ */

/**
 * @brief Abstract interface for a "robot" plugin. Several can be attached to the same robot at
 *        once, and to any robot type. Each instance is given full API access to its own robot,
 *        plus read-only states of neighboring robots (of any type) within a configurable radius.
 */
class RobotPlugin {

public:
  virtual ~RobotPlugin() = default;

  /**
   * @brief Initializes the plugin. Called once after all the robots are spawned.
   *
   * @param node the sub-node given to this plugin instance
   * @param common_handlers handlers shared between all the robot plugins
   * @param private_handlers handlers provided individually to this plugin
   *
   * @return true if success, return false also when the robot is of an unsupported type
   */
  virtual bool initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<RobotPluginCommonHandlers_t> common_handlers,
                          std::shared_ptr<RobotPluginPrivateHandlers_t> private_handlers) = 0;

  /**
   * @brief Called once per simulation step, before the robot is stepped. The plugin is expected to
   *        drive its robot, if desired, during this call.
   *
   * @param dt the simulation step size [s]
   * @param sim_time the current simulation time
   * @param neighbors states of the other robots within the current neighbor radius, snapshot before the step
   */
  virtual void update(const double dt, const rclcpp::Time &sim_time, const std::vector<RobotPluginNeighborState_t> &neighbors) = 0;
};

//}

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_ROBOT_PLUGIN_H
