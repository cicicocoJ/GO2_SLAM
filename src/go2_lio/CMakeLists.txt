cmake_minimum_required(VERSION 3.5)
project(go2_lio)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  scripts
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
