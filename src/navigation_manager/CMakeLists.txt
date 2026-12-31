cmake_minimum_required(VERSION 3.16)
project(navigation_manager LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(nlohmann_json REQUIRED)
set(mission_deps action_msgs rclcpp rclcpp_action nav2_msgs nav_msgs geometry_msgs std_msgs std_srvs tf2 tf2_ros)
foreach(dependency IN LISTS mission_deps)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(a1_policy STATIC "src/mission/policy.cc")
target_include_directories(a1_policy PUBLIC include/navigation_manager)
target_compile_features(a1_policy PUBLIC cxx_std_17)
target_link_libraries(a1_policy PUBLIC nlohmann_json::nlohmann_json)

add_executable(a1_mission "src/mission/node.cc")
target_link_libraries(a1_mission a1_policy)
ament_target_dependencies(a1_mission ${mission_deps})

include(CTest)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(navigation_config test/test_navigation.py)
  add_executable(a1_policy_test "test/policy_test.cc")
  target_link_libraries(a1_policy_test PRIVATE a1_policy)
  add_test(NAME mission_policy COMMAND a1_policy_test)
  install(TARGETS a1_policy_test DESTINATION lib/${PROJECT_NAME})
endif()

ament_python_install_package(${PROJECT_NAME})
install(TARGETS a1_mission DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/health DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE)
# The offline archive rebuilds its own native targets on the destination machine.
install(FILES CMakeLists.txt DESTINATION share/${PROJECT_NAME})
install(DIRECTORY src include scripts test DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE)
ament_package()
