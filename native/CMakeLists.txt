cmake_minimum_required(VERSION 3.16)
project(web_control_native LANGUAGES C CXX)

find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(action_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(dddmr_coop_msgs REQUIRED)
find_package(interface REQUIRED)
find_package(std_srvs REQUIRED)
find_package(PCL REQUIRED COMPONENTS io)
find_package(lio_sam_hesai QUIET)
find_package(keyboard_handler REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_transport REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_path(JSON_INCLUDE_DIRECTORY nlohmann/json.hpp REQUIRED)

add_library(web_control_terrain STATIC terrain.cpp cloud_response.cpp)
target_compile_features(web_control_terrain PUBLIC cxx_std_17)
target_include_directories(web_control_terrain PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR} ${JSON_INCLUDE_DIRECTORY})
target_link_libraries(web_control_terrain PUBLIC ${visualization_msgs_TARGETS})

add_library(web_control_services STATIC catalog.cpp diagnostics.cpp managed_processes.cpp robot_control.cpp)
target_compile_features(web_control_services PUBLIC cxx_std_17)
target_include_directories(web_control_services PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR} ${JSON_INCLUDE_DIRECTORY})
target_link_libraries(web_control_services PUBLIC
  rclcpp::rclcpp rosbag2_cpp::rosbag2_cpp rosbag2_transport::rosbag2_transport
  yaml-cpp Threads::Threads keyboard_handler::keyboard_handler ${action_msgs_TARGETS} ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})

add_executable(web_control_cpp
  web_control.cpp dual_control.cpp http_server.cpp scene.cpp system_status.cpp tf_tree.cpp)
target_include_directories(web_control_cpp SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(web_control_cpp PRIVATE
  WEB_CONTROL_STATIC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../static")
target_link_libraries(web_control_cpp PRIVATE
  web_control_terrain web_control_services Boost::system ament_index_cpp::ament_index_cpp
  ${interface_TARGETS} ${rcl_interfaces_TARGETS} ${rosgraph_msgs_TARGETS}
  ${std_msgs_TARGETS} ${tf2_msgs_TARGETS}
  tf2_ros::tf2_ros ${dddmr_coop_msgs_TARGETS} ${std_srvs_TARGETS} ${PCL_LIBRARIES})
if(lio_sam_hesai_FOUND)
  target_compile_definitions(web_control_cpp PRIVATE WEB_CONTROL_HAS_LIO_SAM)
  target_link_libraries(web_control_cpp PRIVATE ${lio_sam_hesai_TARGETS})
endif()

include(CTest)
if(BUILD_TESTING)
  set(terrain_test_source "${CMAKE_CURRENT_SOURCE_DIR}/../tests/native/terrain_test.cpp")
  if(NOT EXISTS "${terrain_test_source}")
    set(terrain_test_source "${CMAKE_CURRENT_SOURCE_DIR}/terrain_test.cpp")
  endif()
  if(EXISTS "${terrain_test_source}")
    add_executable(terrain_test "${terrain_test_source}")
    target_link_libraries(terrain_test PRIVATE web_control_terrain)
    add_test(NAME terrain_conversion COMMAND terrain_test)
  endif()
  foreach(component IN ITEMS catalog diagnostics managed_processes robot_control)
    set(test_source "${CMAKE_CURRENT_SOURCE_DIR}/../tests/native/${component}_test.cpp")
    if(NOT EXISTS "${test_source}")
      set(test_source "${CMAKE_CURRENT_SOURCE_DIR}/${component}_test.cpp")
    endif()
    if(EXISTS "${test_source}")
      add_executable(${component}_test "${test_source}")
      target_link_libraries(${component}_test PRIVATE web_control_services)
      add_test(NAME ${component} COMMAND ${component}_test)
    endif()
  endforeach()
endif()
