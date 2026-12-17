cmake_minimum_required(VERSION 3.0.2)
project(first_project)

add_compile_options(-std=c++11)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs message_filters message_generation nav_msgs roscpp sensor_msgs tf
)

add_message_files(FILES sector_times.msg)
generate_messages()
catkin_package(CATKIN_DEPENDS message_runtime)

include_directories(${catkin_INCLUDE_DIRS})
foreach(node odometer gps_odometer sector_times)
  add_executable(${node} src/${node}.cpp)
  add_dependencies(${node} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${node} ${catkin_LIBRARIES})
endforeach()

install(TARGETS odometer gps_odometer sector_times
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
