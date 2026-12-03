cmake_minimum_required(VERSION 3.5)
project(mrs_dynamics_simulator)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(DEPENDENCIES
  rclcpp
  rclcpp_components
  mrs_lib
  pluginlib
  geometry_msgs
  nav_msgs
  std_msgs
  sensor_msgs
  rosgraph_msgs
  visualization_msgs
  std_srvs
  tf2_ros
  mrs_msgs
  Eigen3
  mrs_dynamics_simulator_core
)

foreach(DEP IN LISTS DEPENDENCIES)
  find_package(${DEP} REQUIRED)
endforeach()

set(LIBRARIES
  MrsDynamicsSimulator_VehicleBase
  MrsDynamicsSimulator_Simulator
)

# | ------------- VehicleBase, for the vehicle plugins ------------- |

add_library(MrsDynamicsSimulator_VehicleBase SHARED
  src/vehicle_base.cpp
  src/imu_sensor.cpp
  src/imu_noise_shaper.cpp
  src/imu_shaping_filters.cpp
)

target_include_directories(MrsDynamicsSimulator_VehicleBase
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(MrsDynamicsSimulator_VehicleBase
  PUBLIC
    rclcpp::rclcpp
    mrs_lib::mrs_lib
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${mrs_msgs_TARGETS}
    tf2_ros::tf2_ros
    Eigen3::Eigen
    mrs_dynamics_simulator_core::mrs_dynamics_simulator_core
)

# | ------------------------- the simulator ------------------------ |

add_library(MrsDynamicsSimulator_Simulator SHARED
  src/dynamics_simulator.cpp
)

target_link_libraries(MrsDynamicsSimulator_Simulator
  MrsDynamicsSimulator_VehicleBase
  rclcpp::rclcpp
  rclcpp_components::component
  mrs_lib::mrs_lib
  pluginlib::pluginlib
  ${rosgraph_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
)

rclcpp_components_register_nodes(MrsDynamicsSimulator_Simulator PLUGIN "mrs_dynamics_simulator::DynamicsSimulator" EXECUTABLE MrsDynamicsSimulator_Simulator)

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

ament_export_libraries(
  ${LIBRARIES}
)

install(
  TARGETS ${LIBRARIES}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY "include/"
  DESTINATION "include/${PROJECT_NAME}"
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY tmux
  USE_SOURCE_PERMISSIONS
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)

ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  ${DEPENDENCIES}
)

ament_package()
