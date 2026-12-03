cmake_minimum_required(VERSION 3.28)
project(mrs_dynamics_simulator_core)

# The PROJECT_IS_TOP_LEVEL checks are used to support embedding into non-ROS
# projects. When embedded, only the header-only target is provided.
if(PROJECT_IS_TOP_LEVEL)
  set(CMAKE_C_STANDARD 99)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)

  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra)
  endif()
endif()

find_package(Eigen3 REQUIRED)

add_library(mrs_dynamics_simulator_core_mrs_dynamics_simulator_core INTERFACE)
add_library(mrs_dynamics_simulator_core::mrs_dynamics_simulator_core ALIAS
  mrs_dynamics_simulator_core_mrs_dynamics_simulator_core
)
set_target_properties(mrs_dynamics_simulator_core_mrs_dynamics_simulator_core
  PROPERTIES
    EXPORT_NAME mrs_dynamics_simulator_core
    OUTPUT_NAME mrs_dynamics_simulator_core
)

target_sources(mrs_dynamics_simulator_core_mrs_dynamics_simulator_core
  INTERFACE FILE_SET HEADERS BASE_DIRS "include"
  FILES
    "include/mrs_dynamics_simulator/core/environment.hpp"
    "include/mrs_dynamics_simulator/core/dynamics_model.hpp"
    "include/mrs_dynamics_simulator/core/rigid_body_model.hpp"
    "include/mrs_dynamics_simulator/core/thrusters.hpp"
    "include/mrs_dynamics_simulator/core/models/fixed_wing.hpp"
    "include/mrs_dynamics_simulator/core/models/marine_vehicle.hpp"
    "include/mrs_dynamics_simulator/core/models/rocket.hpp"
)

target_link_libraries(mrs_dynamics_simulator_core_mrs_dynamics_simulator_core
  INTERFACE
    Eigen3::Eigen
)

## --------------------------------------------------------------
## |                            test                            |
## --------------------------------------------------------------

if(PROJECT_IS_TOP_LEVEL AND ENABLE_TESTS)

  find_package(mrs_cmake REQUIRED)
  mrs_verify_interface_header_sets(
    mrs_dynamics_simulator_core_mrs_dynamics_simulator_core
  )

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_models test/test_models.cpp)
  target_link_libraries(test_models mrs_dynamics_simulator_core::mrs_dynamics_simulator_core)

  find_package(ament_cmake_clang_format REQUIRED)
  ament_clang_format(CONFIG_FILE "${PROJECT_SOURCE_DIR}/.clang-format")
  find_package(ament_cmake_xmllint REQUIRED)
  ament_xmllint()

endif()

## --------------------------------------------------------------
## |                           install                          |
## --------------------------------------------------------------

if(PROJECT_IS_TOP_LEVEL)

  find_package(ament_cmake REQUIRED)

  install(
    TARGETS
      mrs_dynamics_simulator_core_mrs_dynamics_simulator_core
    EXPORT "export_${PROJECT_NAME}"
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    FILE_SET HEADERS DESTINATION "include/${PROJECT_NAME}"
  )

  ament_export_targets("export_${PROJECT_NAME}" HAS_LIBRARY_TARGET)

  ament_export_dependencies(
    Eigen3
  )

  ament_package()

endif()
