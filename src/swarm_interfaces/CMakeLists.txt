cmake_minimum_required(VERSION 3.16)
project(swarm_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/DroneStatus.msg msg/FleetStatus.msg msg/NavCommand.msg msg/NavStatus.msg
  msg/NoFlyZone.msg msg/Environment.msg msg/MissionStatus.msg msg/MissionEvent.msg
  srv/AssignDestination.srv srv/MissionControl.srv srv/ConfigureFleet.srv srv/SetEnvironment.srv
  action/FlyTo.action
  DEPENDENCIES geometry_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
