cmake_minimum_required(VERSION 3.5)
project(global_optimizer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(GTSAM REQUIRED)
find_package(ament_cmake_auto REQUIRED)

find_package(lioamm_localizer_msgs REQUIRED)

ament_auto_find_build_dependencies()

include_directories(include ${PCL_INCLUDE_DIRS} ${GTSAM_INCLUDE_DIR})

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/${PROJECT_NAME}
  src/optimization.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "global_optimizer::GlobalOptimizer"
  EXECUTABLE ${PROJECT_NAME}_node
)

target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES}  ${GTSAM_LIBRARY_DIRS} gtsam gtsam_unstable)

ament_target_dependencies(${PROJECT_NAME}
  lioamm_localizer_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(INSTALL_TO_SHARE launch rviz config)
