cmake_minimum_required(VERSION 3.8)
project(cap_bot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# 데이터 디렉터리만 install. 코드는 zltech_ros2가 담당하므로 빌드 타깃 없음.
install(DIRECTORY launch config maps rviz
  DESTINATION share/${PROJECT_NAME}
)

# Python 스크립트
install(PROGRAMS
  scripts/straighten_map.py
  scripts/drive_node.py
  scripts/costmap_cleaner.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()