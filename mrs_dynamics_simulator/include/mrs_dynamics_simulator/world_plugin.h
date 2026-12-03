#ifndef MRS_DYNAMICS_SIMULATOR_WORLD_PLUGIN_H
#define MRS_DYNAMICS_SIMULATOR_WORLD_PLUGIN_H

/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/param_loader.h>

#include <mrs_dynamics_simulator/vehicle.h>

//}

namespace mrs_dynamics_simulator
{

/* struct WorldPluginCommonHandlers_t //{ */

/**
 * @brief Handlers shared by all loaded world plugins. Constructed once by the DynamicsSimulator node.
 */
struct WorldPluginCommonHandlers_t
{
  rclcpp::Node::SharedPtr node; ///< the parent simulator node

  /**
   * @brief every vehicle in the simulation, of any type, stable for the lifetime of the node
   */
  std::vector<std::shared_ptr<Vehicle>> vehicles;
};

//}

/* struct WorldPluginPrivateHandlers_t //{ */

/**
 * @brief Handlers provided individually to each world plugin instance.
 */
struct WorldPluginPrivateHandlers_t
{
  std::unique_ptr<mrs_lib::ParamLoader> param_loader;        ///< this plugin's own scoped param loader
  std::shared_ptr<mrs_lib::ParamLoader> parent_param_loader; ///< the simulator's param loader, for copyYamls()
  std::string                           runtime_name;        ///< the name under which this plugin was loaded
};

//}

/* class WorldPlugin //{ */

/**
 * @brief Abstract interface for a "world" plugin. A world plugin runs as a single instance per
 *        simulation. It can access every vehicle and modify the environment (wind, currents, ...).
 */
class WorldPlugin {

public:
  virtual ~WorldPlugin() = default;

  /**
   * @brief Initializes the plugin. Called once after all the vehicles are spawned.
   *
   * @return true if success
   */
  virtual bool initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<WorldPluginCommonHandlers_t> common_handlers,
                          std::shared_ptr<WorldPluginPrivateHandlers_t> private_handlers) = 0;

  /**
   * @brief Called once per simulation step, before the vehicles are stepped.
   *
   * @param dt the simulation step size [s]
   * @param sim_time the current simulation time
   * @param env the environment, can be modified
   */
  virtual void update(const double dt, const rclcpp::Time &sim_time, Environment &env) = 0;
};

//}

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_WORLD_PLUGIN_H
