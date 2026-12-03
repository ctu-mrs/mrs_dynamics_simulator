cmake_minimum_required(VERSION 3.5)
project(mrs_dynamics_simulator_vehicles)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# 1 == use rclcpp::Timer implementation in the HW API plugin
# 0 == use MRS's thread timer implementation
set(USE_ROS_TIMER 0)

set(DEPENDENCIES
  rclcpp
  mrs_lib
  pluginlib
  ament_index_cpp
  std_msgs
  sensor_msgs
  nav_msgs
  tf2_ros
  mrs_msgs
  mrs_uav_hw_api
  Eigen3
  mrs_dynamics_simulator
  mrs_dynamics_simulator_core
  mrs_dynamics_simulator_msgs
  mrs_multirotor_simulator_core
)

foreach(DEP IN LISTS DEPENDENCIES)
  find_package(${DEP} REQUIRED)
endforeach()

## --------------------------------------------------------------
## |                       vehicle types                        |
## --------------------------------------------------------------

# one library per vehicle type, each is a pluginlib plugin and a regular library
# which the robot plugins can link against to access the type-specific API
set(VEHICLES
  Multirotor:multirotor
  FixedWing:fixed_wing
  Marine:marine
  Rocket:rocket
)

set(LIBRARIES "")

foreach(VEHICLE IN LISTS VEHICLES)

  string(REPLACE ":" ";" VEHICLE_PARTS ${VEHICLE})
  list(GET VEHICLE_PARTS 0 VEHICLE_NAME)
  list(GET VEHICLE_PARTS 1 VEHICLE_SOURCE)

  set(LIBRARY_NAME MrsDynamicsSimulatorVehicles_${VEHICLE_NAME})

  add_library(${LIBRARY_NAME} SHARED
    src/${VEHICLE_SOURCE}.cpp
  )

  target_include_directories(${LIBRARY_NAME}
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )

  target_link_libraries(${LIBRARY_NAME}
    PUBLIC
      mrs_dynamics_simulator::MrsDynamicsSimulator_VehicleBase
      mrs_dynamics_simulator_core::mrs_dynamics_simulator_core
      ${mrs_dynamics_simulator_msgs_TARGETS}
      rclcpp::rclcpp
      mrs_lib::mrs_lib
      Eigen3::Eigen
    PRIVATE
      pluginlib::pluginlib
      ament_index_cpp::ament_index_cpp
      ${std_msgs_TARGETS}
      ${sensor_msgs_TARGETS}
  )

  list(APPEND LIBRARIES ${LIBRARY_NAME})

endforeach()

target_link_libraries(MrsDynamicsSimulatorVehicles_Multirotor
  PUBLIC
    mrs_multirotor_simulator_core::mrs_multirotor_simulator_core
    ${mrs_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
)

## --------------------------------------------------------------
## |              HW API plugin (multirotors only)              |
## --------------------------------------------------------------

add_library(MrsDynamicsSimulatorVehicles_MultirotorHwApiPlugin SHARED
  src/multirotor_hw_api_plugin.cpp
)

target_link_libraries(MrsDynamicsSimulatorVehicles_MultirotorHwApiPlugin
  rclcpp::rclcpp
  mrs_lib::mrs_lib
  pluginlib::pluginlib
  mrs_uav_hw_api::mrs_uav_hw_api
  ${mrs_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
  Eigen3::Eigen
)

target_compile_definitions(MrsDynamicsSimulatorVehicles_MultirotorHwApiPlugin PRIVATE USE_ROS_TIMER=${USE_ROS_TIMER})

list(APPEND LIBRARIES MrsDynamicsSimulatorVehicles_MultirotorHwApiPlugin)

## --------------------------------------------------------------
## |                       export plugins                       |
## --------------------------------------------------------------

# <package of the base class>, <relative path to the xml>
pluginlib_export_plugin_description_file(mrs_dynamics_simulator plugins.xml)
pluginlib_export_plugin_description_file(mrs_uav_hw_api hw_api_plugins.xml)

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
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)

ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  rclcpp
  mrs_lib
  Eigen3
  mrs_msgs
  sensor_msgs
  mrs_dynamics_simulator
  mrs_dynamics_simulator_core
  mrs_dynamics_simulator_msgs
  mrs_multirotor_simulator_core
)

ament_package()
