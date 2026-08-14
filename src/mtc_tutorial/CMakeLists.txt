cmake_minimum_required(VERSION 3.8)
project(mtc_tutorial)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

add_executable(mtc_node src/mtc_node.cpp)
target_include_directories(mtc_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  mtc_node
  "moveit_task_constructor_core"
  "rclcpp"
  "moveit_ros_planning_interface"
  "moveit_msgs"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 笛卡尔空间直线运动节点 ----
add_executable(mtc_cartesian_move src/mtc_cartesian_move.cpp)
target_include_directories(mtc_cartesian_move PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_cartesian_move PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  mtc_cartesian_move
  "moveit_task_constructor_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 爪子水平朝前节点 ----
add_executable(mtc_forward_grasp src/mtc_forward_grasp.cpp)
target_include_directories(mtc_forward_grasp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_forward_grasp PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  mtc_forward_grasp
  "moveit_task_constructor_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 抓取-旋转-前进循环节点 ----
add_executable(mtc_grasp_rotate_advance src/mtc_grasp_rotate_advance.cpp)
target_include_directories(mtc_grasp_rotate_advance PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_grasp_rotate_advance PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  mtc_grasp_rotate_advance
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 抓取-旋转-前进循环节点 (分步交互版) ----
add_executable(mtc_grasp_rotate_advance_step src/mtc_grasp_rotate_advance_step.cpp)
target_include_directories(mtc_grasp_rotate_advance_step PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_grasp_rotate_advance_step PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  mtc_grasp_rotate_advance_step
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 固定姿势沿 X 轴前进 20cm 节点 ----
add_executable(mtc_advance_x20 src/mtc_advance_x20.cpp)
target_include_directories(mtc_advance_x20 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_advance_x20 PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  mtc_advance_x20
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 交替姿态前进 20cm 节点 (姿态1/姿态2交替) ----
add_executable(mtc_advance_x20_alt src/mtc_advance_x20_alt.cpp)
target_include_directories(mtc_advance_x20_alt PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_advance_x20_alt PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  mtc_advance_x20_alt
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

# ---- 固定姿势沿 X 轴前进 20cm 节点 (先转 joint7 90°) ----
add_executable(mtc_advance_x20_rot90 src/mtc_advance_x20_rot90.cpp)
target_include_directories(mtc_advance_x20_rot90 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_advance_x20_rot90 PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  mtc_advance_x20_rot90
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "tf2_geometry_msgs"
  "tf2_eigen"
)

install(TARGETS mtc_node mtc_cartesian_move mtc_forward_grasp mtc_grasp_rotate_advance mtc_grasp_rotate_advance_step mtc_advance_x20 mtc_advance_x20_rot90 mtc_advance_x20_alt
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
