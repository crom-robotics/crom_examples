cmake_minimum_required(VERSION 3.16)
project(icreate3_nav NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY params DESTINATION share/${PROJECT_NAME})
# The map of the place is yours, and not kept in git: installed when it is there.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/maps")
  install(DIRECTORY maps DESTINATION share/${PROJECT_NAME})
endif()

ament_package()
