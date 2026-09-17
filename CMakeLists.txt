cmake_minimum_required(VERSION 3.8)
project(our_bot_description)

# 1. Find ROS 2 Build Tools
find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)

# 2. Install the Folders (Crucial for Gazebo to find meshes)
install(DIRECTORY
  config
  launch
  meshes
  urdf
  worlds
  rviz
  maps
  DESTINATION share/${PROJECT_NAME}
)

# 3. Finalize
ament_package()
