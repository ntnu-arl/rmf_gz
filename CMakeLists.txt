cmake_minimum_required(VERSION 3.8)
project(rmf_gz)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)

# Gazebo system holding the simulation until the controller has the latest scan
# (loaded from robots/rmf/model.sdf, inert unless RMF_LIDAR_LOCKSTEP=1)
add_library(RmfLidarLockstep SHARED src/LidarLockstep.cc)
target_compile_features(RmfLidarLockstep PRIVATE cxx_std_17)
target_link_libraries(RmfLidarLockstep
    gz-sim8::gz-sim8
    gz-plugin2::register
    gz-transport13::gz-transport13
)
install(TARGETS RmfLidarLockstep LIBRARY DESTINATION lib)

install(
    DIRECTORY launch rviz resources
    DESTINATION share/${PROJECT_NAME}
)
file(GLOB PY_SCRIPTS scripts/*.py)
install(PROGRAMS
    ${PY_SCRIPTS}
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
