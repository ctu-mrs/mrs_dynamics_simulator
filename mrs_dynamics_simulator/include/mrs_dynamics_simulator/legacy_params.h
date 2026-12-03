#ifndef MRS_DYNAMICS_SIMULATOR_LEGACY_PARAMS_H
#define MRS_DYNAMICS_SIMULATOR_LEGACY_PARAMS_H

/**
 * Backwards compatibility with the configs of the MRS Multirotor Simulator.
 *
 * The legacy keys never appear in the configs shipped with the dynamics simulator, i.e., when one is present,
 * it was set by the user (custom_config), so it overrides the dynamics simulator's defaults. The new per-vehicle
 * keys ("<vehicle_name>/...") still take precedence over the legacy (global) ones.
 */

/* includes //{ */

#include <mutex>
#include <optional>
#include <set>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/param_loader.h>

//}

namespace mrs_dynamics_simulator
{

/* warnLegacyParam() //{ */

/**
 * @brief prints a deprecation warning, once per legacy key per process
 */
inline void warnLegacyParam(const rclcpp::Logger &logger, const std::string &legacy_key, const std::string &new_key) {

  static std::mutex            mutex;
  static std::set<std::string> warned;

  std::scoped_lock lock(mutex);

  if (warned.insert(legacy_key).second) {
    RCLCPP_WARN(logger, "'%s' is from the MRS Multirotor Simulator, it is still supported, but '%s' should be used instead", legacy_key.c_str(),
                new_key.c_str());
  }
}

//}

/* legacyPluginClassName() //{ */

/**
 * @brief the class name (without the namespace) of the port of a plugin of the MRS Multirotor Simulator,
 *        e.g., "mrs_multirotor_simulator_plugins::BoidsUavPlugin" -> "BoidsRobotPlugin"
 */
inline std::string legacyPluginClassName(const std::string &legacy_address) {

  const auto  pos  = legacy_address.rfind("::");
  std::string name = pos == std::string::npos ? legacy_address : legacy_address.substr(pos + 2);

  const std::string uav_suffix = "UavPlugin";

  if (name.ends_with(uav_suffix)) {
    name = name.substr(0, name.size() - uav_suffix.size()) + "RobotPlugin";
  }

  return name;
}

//}

/* loadLegacyParam() //{ */

/**
 * @brief loads the legacy param, if present, into value (left untouched otherwise)
 *
 * Only looks into the YAML files. Does not mark the key as loaded in the param loader, i.e., it can be called
 * repeatedly and by multiple vehicles, and does not print anything when the key is not present.
 *
 * @param warn_as the legacy key and the new key printed in the deprecation warning (once per legacy key), e.g., "<uav_name>/type"
 *                instead of the actual key to warn just once for all the vehicles, {legacy_key, new_key} by default
 *
 * @return true if the legacy param was present
 */
template <typename T>
bool loadLegacyParam(mrs_lib::ParamLoader &param_loader, const rclcpp::Logger &logger, const std::string &legacy_key, T &value, const std::string &new_key,
                     const std::optional<std::pair<std::string, std::string>> &warn_as = std::nullopt) {

  // the legacy configs are YAML files, look only there, and quietly fall back to the default when not found
  mrs_lib::ParamProvider::get_options_t<T> opts;

  opts.use_rosparam                  = false;
  opts.declare_options.default_value = value;

  T tmp;

  if (param_loader.getParamProvider().getParamResult(legacy_key, tmp, opts) != mrs_lib::ParamProvider::get_result_t::LOADED) {
    return false;
  }

  value = tmp;

  if (warn_as) {
    warnLegacyParam(logger, warn_as->first, warn_as->second);
  } else {
    warnLegacyParam(logger, legacy_key, new_key);
  }

  return true;
}

//}

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_LEGACY_PARAMS_H
