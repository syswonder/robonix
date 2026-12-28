cmake_minimum_required(VERSION 3.8)
project(piper_description)
find_package(ament_cmake REQUIRED)

install(FILES piper_description.urdf piper_no_gripper_description.urdf
              piper_description.xacro piper_no_gripper_description.xacro
        DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
