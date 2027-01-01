choreonoid_add_drone_controller(YourDroneController YourDroneController.cpp)
set_property(TARGET YourDroneController APPEND PROPERTY INSTALL_RPATH "${CHOREONOID_PLUGIN_DIR}")

ament_target_dependencies(
    YourDroneController rclcpp geometry_msgs sensor_msgs)

choreonoid_add_simple_controller(
    TwistPublisherController TwistPublisherController.cpp)

ament_target_dependencies(
    TwistPublisherController rclcpp geometry_msgs sensor_msgs)
