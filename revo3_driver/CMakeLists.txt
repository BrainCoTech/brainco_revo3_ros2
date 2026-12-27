# =============================================================================
# revo3_driver - BrainCo Revo3 ros2_control hardware interface
# Uses the v2 C++ API from revo3/revo3.hpp.
# =============================================================================

cmake_minimum_required(VERSION 3.16)
project(revo3_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(BRAINCO_SDK_VENDOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor")
set(BRAINCO_SDK_INCLUDE_DIR "${BRAINCO_SDK_VENDOR_DIR}/dist/include")
set(BRAINCO_SDK_LIB_DIR     "${BRAINCO_SDK_VENDOR_DIR}/dist/shared/linux")
set(BRAINCO_SDK_LIB_PATH    "${BRAINCO_SDK_LIB_DIR}/libbc_revo3_sdk.so")
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/sdk-version.txt"
  BRAINCO_SDK_DEFAULT_VERSION LIMIT_COUNT 1)
if(DEFINED ENV{BRAINCO_REVO3_SDK_VERSION} AND NOT "$ENV{BRAINCO_REVO3_SDK_VERSION}" STREQUAL "")
  set(BRAINCO_SDK_REQUIRED_VERSION "$ENV{BRAINCO_REVO3_SDK_VERSION}")
else()
  set(BRAINCO_SDK_REQUIRED_VERSION "${BRAINCO_SDK_DEFAULT_VERSION}")
endif()
if(NOT EXISTS "${BRAINCO_SDK_VENDOR_DIR}/VERSION")
  message(FATAL_ERROR
    "Revo3 SDK version marker missing. Run: bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/download_sdk.sh")
endif()
file(STRINGS "${BRAINCO_SDK_VENDOR_DIR}/VERSION" BRAINCO_SDK_VERSION_LINE LIMIT_COUNT 1)
string(REGEX MATCH "^[^ ]+" BRAINCO_SDK_INSTALLED_VERSION "${BRAINCO_SDK_VERSION_LINE}")
if(NOT BRAINCO_SDK_INSTALLED_VERSION STREQUAL BRAINCO_SDK_REQUIRED_VERSION)
  message(FATAL_ERROR
    "Revo3 SDK ${BRAINCO_SDK_INSTALLED_VERSION} is installed, but ${BRAINCO_SDK_REQUIRED_VERSION} "
    "is required. Run: bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/download_sdk.sh")
endif()

if(NOT EXISTS "${BRAINCO_SDK_INCLUDE_DIR}/revo3-sdk.h" OR
   NOT EXISTS "${BRAINCO_SDK_INCLUDE_DIR}/revo3/revo3.hpp")
  message(FATAL_ERROR
    "Revo3 v2 SDK headers not found in ${BRAINCO_SDK_INCLUDE_DIR}\n"
    "Run: bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/download_sdk.sh")
endif()

if(NOT EXISTS "${BRAINCO_SDK_LIB_PATH}")
  message(FATAL_ERROR
    "libbc_revo3_sdk.so not found at ${BRAINCO_SDK_LIB_PATH}\n"
    "Run: bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/download_sdk.sh")
endif()

add_library(bc_revo3_sdk SHARED IMPORTED GLOBAL)
set_target_properties(bc_revo3_sdk PROPERTIES
  IMPORTED_LOCATION "${BRAINCO_SDK_LIB_PATH}"
  IMPORTED_NO_SONAME TRUE
  INTERFACE_INCLUDE_DIRECTORIES "${BRAINCO_SDK_INCLUDE_DIR}"
)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TouchModuleData.msg"
  "msg/TouchFrame.msg"
  "msg/HandVisionState.msg"
  DEPENDENCIES std_msgs
)

set(REVO3_DRIVER_TARGET ${PROJECT_NAME}_hardware)
add_library(${REVO3_DRIVER_TARGET} SHARED
  src/revo3_hand_api.cpp
  src/revo3_hand_hardware.cpp
  src/revo3_touch_pipeline.cpp
)

target_compile_features(${REVO3_DRIVER_TARGET} PUBLIC c_std_99 cxx_std_17)

target_include_directories(${REVO3_DRIVER_TARGET} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${REVO3_DRIVER_TARGET}
  pluginlib
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  std_msgs
  std_srvs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(${REVO3_DRIVER_TARGET} bc_revo3_sdk "${cpp_typesupport_target}")

set_target_properties(${REVO3_DRIVER_TARGET} PROPERTIES
  OUTPUT_NAME   "${PROJECT_NAME}"
  BUILD_RPATH   "${BRAINCO_SDK_LIB_DIR}"
  INSTALL_RPATH "\$ORIGIN"
)

# Standalone, read-only SDK diagnostic. It intentionally avoids rclcpp and
# ros2_control so SDK/firmware/transport failures can be reproduced in isolation.
add_executable(revo3_sdk_diagnostic tools/revo3_sdk_diagnostic.cpp)
add_executable(revo3_sdk_touch_diagnostic tools/revo3_sdk_touch_diagnostic.cpp)
target_compile_features(revo3_sdk_diagnostic PUBLIC cxx_std_17)
target_compile_features(revo3_sdk_touch_diagnostic PUBLIC cxx_std_17)
target_link_libraries(revo3_sdk_diagnostic bc_revo3_sdk)
target_link_libraries(revo3_sdk_touch_diagnostic bc_revo3_sdk)
set_target_properties(revo3_sdk_diagnostic revo3_sdk_touch_diagnostic PROPERTIES
  BUILD_RPATH   "${BRAINCO_SDK_LIB_DIR}"
  INSTALL_RPATH "\$ORIGIN/.."
)

pluginlib_export_plugin_description_file(hardware_interface revo3_driver_plugins.xml)

# A separate, SDK-free broadcaster publishes only dynamic touch state.
add_library(revo3_touch_summary_broadcaster SHARED src/touch_summary_broadcaster.cpp)
target_compile_features(revo3_touch_summary_broadcaster PUBLIC cxx_std_17)
target_include_directories(revo3_touch_summary_broadcaster PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(revo3_touch_summary_broadcaster
  controller_interface control_msgs hardware_interface pluginlib rclcpp realtime_tools)
pluginlib_export_plugin_description_file(controller_interface revo3_controller_plugins.xml)
install(TARGETS revo3_touch_summary_broadcaster
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)


install(DIRECTORY include/ DESTINATION include)
install(FILES "${BRAINCO_SDK_INCLUDE_DIR}/revo3-sdk.h" DESTINATION include)
install(DIRECTORY "${BRAINCO_SDK_INCLUDE_DIR}/revo3/" DESTINATION include/revo3)
if(EXISTS "${BRAINCO_SDK_INCLUDE_DIR}/zlgcan")
  install(DIRECTORY "${BRAINCO_SDK_INCLUDE_DIR}/zlgcan/" DESTINATION include/zlgcan)
endif()
install(FILES "${BRAINCO_SDK_LIB_PATH}" DESTINATION lib)

install(
  TARGETS ${REVO3_DRIVER_TARGET}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS revo3_sdk_diagnostic revo3_sdk_touch_diagnostic
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS vitai_node/vitai_sensor_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME vitai_sensor_node
)

install(PROGRAMS examples/test_vitai_pub.py
  DESTINATION lib/${PROJECT_NAME} RENAME test_vitai_pub)

install(PROGRAMS scripts/left_touch_image_node.py
  DESTINATION lib/${PROJECT_NAME} RENAME left_touch_image_node)

# Optional GUI executable subscribes to ROS topics; no SDK/camera ownership.
install(PROGRAMS vitai_node/vitai_viewer.py
  DESTINATION lib/${PROJECT_NAME} RENAME vitai_viewer)
install(FILES vitai_node/vitai_viewer_data.py DESTINATION lib/${PROJECT_NAME})

install(FILES vitai_node/vitai_backend.py vitai_node/vision_touch_routing.py
  DESTINATION lib/${PROJECT_NAME})
# Optional vision SDK: keep its dependencies private to the ViTai process.
# Motor-only builds remain valid without downloading the Python SDK.
install(DIRECTORY "${BRAINCO_SDK_VENDOR_DIR}/dist/py/site-packages/"
  DESTINATION lib/${PROJECT_NAME}/vendor/site-packages
  OPTIONAL
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
# Keep each model with its normalization_params.json and other sidecar files.
# YAML paths such as vendor/vitai/models/... are relative to the package share.
# Optional so deployments without vision/force models can still build.
install(DIRECTORY "${BRAINCO_SDK_VENDOR_DIR}/vitai/models"
  DESTINATION share/${PROJECT_NAME}/vendor/vitai
  OPTIONAL)
install(FILES revo3_driver_plugins.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config scripts
  DESTINATION share/${PROJECT_NAME}/
  USE_SOURCE_PERMISSIONS
  PATTERN "dist" EXCLUDE)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  pluginlib rclcpp rclcpp_lifecycle hardware_interface std_msgs std_srvs rosidl_default_runtime
  controller_interface control_msgs realtime_tools)

if(BUILD_TESTING)
  add_executable(touch_acquisition_test tests/touch_acquisition_test.cpp)
  target_compile_features(touch_acquisition_test PRIVATE cxx_std_17)
  target_include_directories(touch_acquisition_test PRIVATE include)
  add_test(NAME touch_acquisition_test COMMAND touch_acquisition_test)

  add_executable(touch_output_test tests/touch_output_test.cpp)
  target_compile_features(touch_output_test PRIVATE cxx_std_17)
  target_link_libraries(touch_output_test bc_revo3_sdk)
  add_test(NAME touch_output_test COMMAND touch_output_test)
endif()

ament_package()
