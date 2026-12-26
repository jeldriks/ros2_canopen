ament_add_gtest(test_node_canopen_base_driver_ros
test_node_canopen_base_driver_ros.cpp
)
target_include_directories(test_node_canopen_base_driver_ros PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_node_canopen_base_driver_ros
  ${canopen_interfaces_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  Boost::thread
  canopen_core::device_container
  canopen_core::node_canopen_driver
  canopen_core::node_canopen_master
  diagnostic_updater::diagnostic_updater
  node_canopen_base_driver
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_components::component_manager
  rclcpp_lifecycle::rclcpp_lifecycle
)




ament_add_gtest(test_base_driver_component
test_base_driver_component.cpp
)
target_include_directories(test_base_driver_component PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_base_driver_component
  ${canopen_interfaces_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  Boost::thread
  canopen_core::device_container
  canopen_core::node_canopen_driver
  canopen_core::node_canopen_master
  diagnostic_updater::diagnostic_updater
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_components::component_manager
  rclcpp_lifecycle::rclcpp_lifecycle
)

ament_add_gtest(test_lely_driver_bridge test_lely_driver_bridge.cpp)
target_link_libraries(test_lely_driver_bridge lely_driver_bridge)

# Buses with one device that has a heartbeat and parameters in its concise DCF.
foreach(bus plain restore keep_alive no_boot nmt_inhibit)
  set(boot_dir ${CMAKE_CURRENT_BINARY_DIR}/${bus})
  add_custom_command(
    OUTPUT ${boot_dir}/master.dcf
    COMMAND ${CMAKE_COMMAND} -E make_directory ${boot_dir}
    COMMAND dcfgen -d ${boot_dir}/ -rS ${bus}.yml
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/boot
    DEPENDS boot/${bus}.yml boot/drive.eds
  )
  list(APPEND boot_dcfs ${boot_dir}/master.dcf)
endforeach()
add_custom_target(test_device_boot_dcf DEPENDS ${boot_dcfs})
ament_add_gtest(test_device_boot test_device_boot.cpp TIMEOUT 120)
target_link_libraries(test_device_boot node_canopen_base_driver)
add_dependencies(test_device_boot test_device_boot_dcf)
target_compile_definitions(test_device_boot PRIVATE
  BOOT_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/boot"
)

file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/master.dcf ${CMAKE_CURRENT_SOURCE_DIR}/slave_types.eds
  DESTINATION ${CMAKE_CURRENT_BINARY_DIR})
