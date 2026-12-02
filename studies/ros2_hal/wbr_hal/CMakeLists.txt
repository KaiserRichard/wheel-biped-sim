cmake_minimum_required(VERSION 3.16)
project(wbr_hal)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

ament_python_install_package(wbr_hal)

option(WBR_HAL_REQUIRE_MUJOCO "Fail configuration if MuJoCo is unavailable" OFF)
set(WBR_HAL_FOUND_MUJOCO OFF)
find_package(mujoco CONFIG QUIET)

add_library(wbr_hal SHARED
  src/delay_layer.cpp
  src/mujoco_backend.cpp
  src/wbr_hal_system.cpp
)
target_compile_features(wbr_hal PUBLIC cxx_std_17)
target_include_directories(wbr_hal PUBLIC include)
ament_target_dependencies(wbr_hal
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
if(TARGET mujoco::mujoco)
  target_link_libraries(wbr_hal mujoco::mujoco)
  target_compile_definitions(wbr_hal PRIVATE WBR_HAL_HAS_MUJOCO)
  set(WBR_HAL_FOUND_MUJOCO ON)
else()
  find_path(WBR_HAL_MUJOCO_INCLUDE_DIR NAMES mujoco/mujoco.h)
  find_library(WBR_HAL_MUJOCO_LIBRARY NAMES mujoco)
  if(WBR_HAL_MUJOCO_INCLUDE_DIR AND WBR_HAL_MUJOCO_LIBRARY)
    target_include_directories(wbr_hal PRIVATE ${WBR_HAL_MUJOCO_INCLUDE_DIR})
    target_link_libraries(wbr_hal ${WBR_HAL_MUJOCO_LIBRARY})
    target_compile_definitions(wbr_hal PRIVATE WBR_HAL_HAS_MUJOCO)
    set(WBR_HAL_FOUND_MUJOCO ON)
  elseif(WBR_HAL_REQUIRE_MUJOCO)
    message(FATAL_ERROR "MuJoCo headers/library not found; set mujoco_DIR or CMAKE_PREFIX_PATH")
  else()
    message(WARNING "MuJoCo not found; plugin will reject mujoco configuration at runtime")
  endif()
endif()
pluginlib_export_plugin_description_file(hardware_interface wbr_hal_plugins.xml)

install(TARGETS wbr_hal
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES wbr_hal_plugins.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config description data DESTINATION share/${PROJECT_NAME})
get_filename_component(WBR_MESH_DIR "../../../models/wbr_cad/meshes" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
install(DIRECTORY "${WBR_MESH_DIR}" DESTINATION share/${PROJECT_NAME}/data)
install(PROGRAMS
  wbr_hal/effort_sine_controller.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS scripts/run_demo.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hal_delay test/test_delay_layer.cpp src/delay_layer.cpp)
  if(TARGET test_hal_delay)
    target_include_directories(test_hal_delay PRIVATE include)
    target_compile_features(test_hal_delay PRIVATE cxx_std_17)
  endif()
  if(WBR_HAL_FOUND_MUJOCO)
    ament_add_gtest(test_mujoco_backend test/test_mujoco_backend.cpp)
    if(TARGET test_mujoco_backend)
      target_link_libraries(test_mujoco_backend wbr_hal)
      file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/data")
      configure_file(data/draw_001.xml data/draw_001.xml COPYONLY)
      file(COPY "${WBR_MESH_DIR}" DESTINATION "${CMAKE_CURRENT_BINARY_DIR}/data")
      target_compile_definitions(test_mujoco_backend PRIVATE
        WBR_TEST_MODEL="${CMAKE_CURRENT_BINARY_DIR}/data/draw_001.xml")
    endif()
  endif()
  if(WBR_HAL_REQUIRE_MUJOCO AND (NOT TARGET test_hal_delay OR NOT TARGET test_mujoco_backend))
    message(FATAL_ERROR "Native verification requires working GoogleTest targets")
  endif()
endif()

ament_package()
