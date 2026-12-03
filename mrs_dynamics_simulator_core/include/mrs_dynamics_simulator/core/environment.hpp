#ifndef MRS_DYNAMICS_SIMULATOR_CORE_ENVIRONMENT_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_ENVIRONMENT_HPP

#include <Eigen/Dense>

#include <optional>
#include <vector>

namespace mrs_dynamics_simulator
{

/**
 * @brief A body of water, modelled as an axis-aligned box in the world frame. Inside its xy
 *        footprint, the solid ground is at bottom_z and the free water surface at surface_z.
 */
struct WaterBody
{
  double x_min     = -1e6;
  double x_max     = 1e6;
  double y_min     = -1e6;
  double y_max     = 1e6;
  double surface_z = 0.0;   // [m]
  double bottom_z  = -50.0; // [m]

  bool contains(const double x, const double y) const {
    return x >= x_min && x <= x_max && y >= y_min && y <= y_max;
  }
};

/**
 * @brief The world shared by all the vehicles in the simulation.
 *
 * The world frame is ENU-like: x, y horizontal, z pointing up, gravity acting along -z.
 * Each dynamics model takes from here whatever it needs (gravity, air density and wind for
 * aerial vehicles, water and current for marine vehicles, terrain height for ground contact).
 */
struct Environment
{
  double g             = 9.81;   // [m/s^2]
  double air_density   = 1.225;  // [kg/m^3]
  double water_density = 1000.0; // [kg/m^3]

  Eigen::Vector3d wind    = Eigen::Vector3d::Zero(); // [m/s], world frame
  Eigen::Vector3d current = Eigen::Vector3d::Zero(); // [m/s], world frame, applies only under the water surface

  double ground_z = 0.0; // [m], height of the solid ground outside of water bodies

  std::vector<WaterBody> water_bodies;

  /**
   * @brief height of the solid ground (terrain or sea floor) at the given xy location
   */
  double groundHeight(const double x, const double y) const {

    for (const auto &wb : water_bodies) {
      if (wb.contains(x, y)) {
        return wb.bottom_z;
      }
    }

    return ground_z;
  }

  /**
   * @brief height of the free water surface at the given xy location, if there is any water
   */
  std::optional<double> waterSurface(const double x, const double y) const {

    for (const auto &wb : water_bodies) {
      if (wb.contains(x, y)) {
        return wb.surface_z;
      }
    }

    return std::nullopt;
  }

  /**
   * @brief height of the first surface an aerial vehicle would land on: the ground, or the water surface above it
   */
  double landingHeight(const double x, const double y) const {

    const auto water = waterSurface(x, y);

    return water ? std::max(*water, groundHeight(x, y)) : groundHeight(x, y);
  }
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_ENVIRONMENT_HPP
