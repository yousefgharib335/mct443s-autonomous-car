cmake_minimum_required(VERSION 3.16)
project(mct443s_description LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes urdf DESTINATION share/${PROJECT_NAME})

ament_package()
