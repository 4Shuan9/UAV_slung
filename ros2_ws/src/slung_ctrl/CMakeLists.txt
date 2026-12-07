cmake_minimum_required(VERSION 3.8)
project(slung_ctrl)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include_directories(include)

# --- 1. Compiler Options ---
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- 2. Find Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# --- 2.1 Custom interfaces ---
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SwingADRCState.msg"
  DEPENDENCIES std_msgs
)

# Gazebo Harmonic sensor interface (environment ENU / tesla).
find_package(gz-sim8 REQUIRED)
find_package(gz-sensors8 REQUIRED COMPONENTS magnetometer)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
add_library(slung_magnetometer_system SHARED src/magnetometer_system.cpp)
target_link_libraries(slung_magnetometer_system
  gz-sim8::gz-sim8 gz-sensors8::magnetometer gz-plugin2::register)
install(TARGETS slung_magnetometer_system LIBRARY DESTINATION lib)

# Codex-generated Gazebo operator-view overlay. No Gazebo system plugin is used.
find_package(gz-gui8 REQUIRED)
find_package(gz-rendering8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Quick)
add_library(SlungTrail SHARED src/slung_trail.cpp src/slung_trail.qrc)
set_target_properties(SlungTrail PROPERTIES AUTOMOC ON AUTORCC ON)
target_link_libraries(SlungTrail PRIVATE gz-gui8::gz-gui8 gz-rendering8::gz-rendering8
  gz-transport13::gz-transport13 gz-plugin2::register Qt5::Core Qt5::Quick)
install(TARGETS SlungTrail LIBRARY DESTINATION lib)

# --- 3. C++ Executables ---
add_executable(slung_control_pd src/slung_control_pd.cpp)
ament_target_dependencies(slung_control_pd rclcpp px4_msgs geometry_msgs std_msgs)
target_link_libraries(slung_control_pd Eigen3::Eigen)

add_executable(slung_control_adrc src/slung_control_adrc.cpp)
ament_target_dependencies(slung_control_adrc rclcpp px4_msgs geometry_msgs std_msgs)
target_link_libraries(slung_control_adrc Eigen3::Eigen)

add_executable(swing_truth src/swing_truth.cpp)
ament_target_dependencies(swing_truth rclcpp geometry_msgs message_filters)
target_link_libraries(swing_truth Eigen3::Eigen)

add_executable(swing_vision src/swing_vision.cpp)
ament_target_dependencies(swing_vision rclcpp geometry_msgs px4_msgs)
target_link_libraries(swing_vision Eigen3::Eigen)

add_executable(swing_eso src/swing_eso.cpp)
ament_target_dependencies(swing_eso rclcpp geometry_msgs px4_msgs)

# The two timestamp-aligned ESO targets share the historical ZOH implementation.
foreach(observer IN ITEMS swing_ta_eso swing_dc_eso)
  add_executable(${observer} src/swing_dc_eso.cpp)
  ament_target_dependencies(${observer} rclcpp geometry_msgs px4_msgs std_msgs)
  target_link_libraries(${observer} Eigen3::Eigen)
endforeach()
target_compile_definitions(swing_ta_eso PRIVATE SLUNG_TA_ESO)

# Codex-generated: basic predictor-based ESO using the frozen LESO model/gains.
add_executable(swing_peso src/swing_peso.cpp)
ament_target_dependencies(swing_peso rclcpp geometry_msgs px4_msgs std_msgs)
target_link_libraries(swing_peso Eigen3::Eigen)

add_executable(swing_ekf_2 src/swing_ekf_2.cpp)
ament_target_dependencies(swing_ekf_2 rclcpp geometry_msgs px4_msgs)
target_link_libraries(swing_ekf_2 Eigen3::Eigen)

add_executable(swing_ekf_3 src/swing_ekf_3.cpp)
ament_target_dependencies(swing_ekf_3 rclcpp px4_msgs geometry_msgs std_msgs)
target_link_libraries(swing_ekf_3 Eigen3::Eigen)

# The ADRC controller and three-state observers share this generated interface.
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(swing_eso "${cpp_typesupport_target}")
target_link_libraries(swing_ta_eso "${cpp_typesupport_target}")
target_link_libraries(swing_dc_eso "${cpp_typesupport_target}")
target_link_libraries(swing_peso "${cpp_typesupport_target}")
target_link_libraries(slung_control_adrc "${cpp_typesupport_target}")
target_link_libraries(swing_ekf_3 "${cpp_typesupport_target}")

# --- 4. Installation ---
install(TARGETS
  slung_control_pd
  slung_control_adrc
  swing_truth
  swing_vision
  swing_eso
  swing_ta_eso
  swing_dc_eso
  swing_peso
  swing_ekf_2
  swing_ekf_3
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/payload_detector.py
  # Codex-generated entry points for the optional interactive task layer.
  scripts/offboard_console.py
  DESTINATION lib/${PROJECT_NAME}
)

# Codex-generated Python reference module used by the interactive entry point.
install(FILES scripts/offboard_reference.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# --- 5. Package Export ---
ament_export_dependencies(rosidl_default_runtime)
ament_package()
