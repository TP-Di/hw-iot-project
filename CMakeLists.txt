cmake_minimum_required(VERSION 3.8)
project(face_tracker)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FaceBox.msg"
  "msg/FaceDetections.msg"
  DEPENDENCIES std_msgs
)

install(PROGRAMS
  face_tracker/publisher.py
  face_tracker/subscriber.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
