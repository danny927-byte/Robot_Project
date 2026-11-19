cmake_minimum_required(VERSION 3.8)
project(delivery_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetObservation.msg"
  "msg/DeliveryStatus.msg"
  "srv/ScanQr.srv"
  "srv/RequestPreparation.srv"
  "srv/GetPreparationStatus.srv"
  "srv/VerifyBag.srv"
  "srv/CancelPreparation.srv"
  "srv/RegisterAppearance.srv"
  "srv/FindTarget.srv"
  "srv/PlanApproach.srv"
  "srv/Handover.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
