cmake_minimum_required(VERSION 3.5)
project(mrs_dynamics_simulator_plugins)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(DEPENDENCIES
  rclcpp
  mrs_lib
  pluginlib
  Eigen3
  mrs_dynamics_simulator
  mrs_dynamics_simulator_vehicles
)

foreach(DEP IN LISTS DEPENDENCIES)
  find_package(${DEP} REQUIRED)
endforeach()

set(LIBRARIES
  MrsDynamicsSimulatorPlugins_RandomizePositionWorldPlugin
  MrsDynamicsSimulatorPlugins_NeighborCountRobotPlugin
  MrsDynamicsSimulatorPlugins_BoidsRobotPlugin
)

# | ------------------ generic, any robot type ------------------ |

add_library(MrsDynamicsSimulatorPlugins_RandomizePositionWorldPlugin SHARED
  src/randomize_position_world_plugin.cpp
)

add_library(MrsDynamicsSimulatorPlugins_NeighborCountRobotPlugin SHARED
  src/neighbor_count_robot_plugin.cpp
)

foreach(LIBRARY MrsDynamicsSimulatorPlugins_RandomizePositionWorldPlugin MrsDynamicsSimulatorPlugins_NeighborCountRobotPlugin)
  target_link_libraries(${LIBRARY}
    rclcpp::rclcpp
    mrs_lib::mrs_lib
    pluginlib::pluginlib
    Eigen3::Eigen
    mrs_dynamics_simulator::MrsDynamicsSimulator_VehicleBase
  )
endforeach()

# | --------- type-specific, links against the vehicle type --------- |

add_library(MrsDynamicsSimulatorPlugins_BoidsRobotPlugin SHARED
  src/boids_robot_plugin.cpp
)

target_link_libraries(MrsDynamicsSimulatorPlugins_BoidsRobotPlugin
  rclcpp::rclcpp
  mrs_lib::mrs_lib
  pluginlib::pluginlib
  Eigen3::Eigen
  mrs_dynamics_simulator_vehicles::MrsDynamicsSimulatorVehicles_Multirotor
)

# <package of the base class>, <relative path to the xml>
pluginlib_export_plugin_description_file(mrs_dynamics_simulator plugins.xml)

## --------------------------------------------------------------
## |                           tests                            |
## --------------------------------------------------------------

if(ENABLE_TESTS)

  find_package(ament_cmake_clang_format REQUIRED)
  ament_clang_format(CONFIG_FILE "${PROJECT_SOURCE_DIR}/.clang-format")
  find_package(ament_cmake_xmllint REQUIRED)
  ament_xmllint()

endif()

## --------------------------------------------------------------
## |                           install                          |
## --------------------------------------------------------------

install(
  TARGETS ${LIBRARIES}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY tmux
  USE_SOURCE_PERMISSIONS
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
