#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLES_COMMON_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLES_COMMON_H

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <mrs_lib/param_loader.h>

#include <mrs_dynamics_simulator/core/rigid_body_model.hpp>

#include <filesystem>

namespace mrs_dynamics_simulator_vehicles
{

/**
 * @brief the default configs of a vehicle type: config/<type>/common.yaml and config/<type>/<model>.yaml, if they exist
 *
 * A model which is not shipped with this package can be defined in the simulator's custom config.
 */
inline std::vector<std::string> defaultConfigFiles(const std::string &type, const std::string &model) {

  const std::filesystem::path dir = std::filesystem::path(ament_index_cpp::get_package_share_directory("mrs_dynamics_simulator_vehicles")) / "config" / type;

  std::vector<std::string> files;

  for (const auto &name : {std::string("common"), model}) {

    const auto path = dir / (name + ".yaml");

    if (std::filesystem::exists(path)) {
      files.push_back(path.string());
    }
  }

  return files;
}

/**
 * @brief loads an optional fixed-size vector, zero when missing
 */
template <int N>
Eigen::Matrix<double, N, 1> loadOptionalVector(mrs_lib::ParamLoader &pl, const std::string &name) {

  std::vector<double> values;
  pl.loadParam(name, values, std::vector<double>(N, 0.0));

  if (values.size() != size_t(N)) {
    throw std::runtime_error("the parameter '" + name + "' should have " + std::to_string(N) + " elements");
  }

  return Eigen::Map<const Eigen::Matrix<double, N, 1>>(values.data());
}

/**
 * @brief loads the rigid body params from "<prefix>/..."
 */
inline void loadRigidBodyParams(mrs_lib::ParamLoader &pl, const std::string &prefix, mrs_dynamics_simulator::RigidBodyParams &params) {

  using mrs_dynamics_simulator::Vector6d;

  pl.loadParam(prefix + "/mass", params.mass);

  Eigen::Vector3d inertia_diag;
  pl.loadMatrixStatic(prefix + "/inertia/diagonal", inertia_diag);

  const Eigen::Vector3d inertia_products = loadOptionalVector<3>(pl, prefix + "/inertia/products"); // [Ixy, Ixz, Iyz]

  // clang-format off
  params.inertia <<
    inertia_diag(0),     inertia_products(0), inertia_products(1),
    inertia_products(0), inertia_diag(1),     inertia_products(2),
    inertia_products(1), inertia_products(2), inertia_diag(2);
  // clang-format on

  params.added_mass = loadOptionalVector<6>(pl, prefix + "/added_mass").asDiagonal();

  pl.loadParam(prefix + "/collision_radius", params.collision_radius);

  pl.loadParam(prefix + "/ground_contact/enabled", params.ground_contact, params.ground_contact);
  pl.loadParam(prefix + "/ground_contact/water_surface_is_solid", params.water_surface_is_solid, params.water_surface_is_solid);
  pl.loadParam(prefix + "/ground_contact/offset", params.contact_offset, params.contact_offset);
  pl.loadParam(prefix + "/ground_contact/friction", params.ground_friction, params.ground_friction);
  pl.loadParam(prefix + "/ground_contact/angular_damping", params.ground_angular_damping, params.ground_angular_damping);
}

} // namespace mrs_dynamics_simulator_vehicles

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLES_COMMON_H
