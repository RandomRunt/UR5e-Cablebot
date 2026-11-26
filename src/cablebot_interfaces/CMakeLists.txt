cmake_minimum_required(VERSION 3.8)
project(cablebot_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BoxDetection.msg"
  "msg/ConnectorDetection.msg"
  "msg/PortDetection.msg"
  "msg/GripperState.msg"
  "msg/GripperTelemetry.msg"
  "srv/GripperControl.srv"
  "action/ExecuteTask.action"
  "action/ManipulateCable.action"
  "srv/VerifyConnection.srv"
  "srv/MoveToPose.srv"
  "srv/MoveToNamed.srv"
  "srv/StartSession.srv"
  "srv/SelectTarget.srv"
  DEPENDENCIES geometry_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
