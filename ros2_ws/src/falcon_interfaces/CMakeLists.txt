cmake_minimum_required(VERSION 3.8)
project(falcon_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Pose6Dof.msg"
  "msg/RelativeAngle.msg"
  "msg/RelativeAngleCollection.msg"
  "msg/FieldOfViewReport.msg"
  "msg/Heartbeat.msg"
  "msg/StatusMessage.msg"
  "srv/InjectFault.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
