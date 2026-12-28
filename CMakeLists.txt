cmake_minimum_required(VERSION 3.14.4)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

project(swri_console)

### ROS PACKAGES ###
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rcutils REQUIRED)
find_package(rmw REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosbag2_transport REQUIRED)

### QT PACKAGES ###
# Prefer Qt5, because it's the version that rosdep installs on Humble and
# Jazzy, even if Qt6 is installed too. Lyrical and newer only install Qt6.
find_package(Qt5 QUIET COMPONENTS Core Gui Widgets)
if(Qt5_FOUND)
  set(QT_VERSION_MAJOR 5)
else()
  find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets)
  set(QT_VERSION_MAJOR 6)
endif()
message(STATUS "Building swri_console against Qt${QT_VERSION_MAJOR}")

# The logger level services that back the node context menu were added in
# rcl_interfaces 1.6.0, which first shipped in Iron.  Older distros (humble is
# still on 1.2.x) have no way to set a remote node's log level at all, so that
# part of the menu is left out there.
if(rcl_interfaces_VERSION VERSION_GREATER_EQUAL "1.6.0")
  set(HAVE_LOGGER_SERVICES TRUE)
else()
  set(HAVE_LOGGER_SERVICES FALSE)
endif()
message(STATUS "Building swri_console with logger level services: ${HAVE_LOGGER_SERVICES}")

set(CMAKE_INCLUDE_CURRENT_DIR ON)

include_directories(include)

set(UI_FILES
  ui/console_window.ui
)
set(HEADER_FILES
  include/swri_console/bag_reader.h
  include/swri_console/console_master.h
  include/swri_console/console_window.h
  include/swri_console/log_database.h
  include/swri_console/log_database_proxy_model.h
  include/swri_console/node_click_handler.h
  include/swri_console/node_list_model.h
  include/swri_console/rosout_log_loader.h
  include/swri_console/ros_thread.h
  include/swri_console/unix_signal_handler.h
)

set(SRC_FILES
  src/bag_reader.cpp
  src/console_master.cpp
  src/console_window.cpp
  src/log_database.cpp
  src/log_database_proxy_model.cpp
  src/node_click_handler.cpp
  src/node_list_model.cpp
  src/rosout_log_loader.cpp
  src/ros_thread.cpp
  src/settings_keys.cpp
  src/theme.cpp
  src/unix_signal_handler.cpp
)

qt_add_resources(RCC_SRCS resources/images.qrc)
qt_add_resources(SRC_FILES resources/theme.qrc)
qt_wrap_ui(SRC_FILES ${UI_FILES})
qt_wrap_cpp(SRC_FILES ${HEADER_FILES})

# Everything except main() is in a static library, so that the tests can use it
# too.  It isn't installed.
add_library(${PROJECT_NAME}_core STATIC ${HEADER_FILES} ${SRC_FILES})

if(HAVE_LOGGER_SERVICES)
  target_compile_definitions(${PROJECT_NAME}_core PRIVATE SWRI_CONSOLE_HAS_LOGGER_SERVICES)
endif()

target_link_libraries(${PROJECT_NAME}_core PUBLIC
  Qt${QT_VERSION_MAJOR}::Core
  Qt${QT_VERSION_MAJOR}::Gui
  Qt${QT_VERSION_MAJOR}::Widgets
  ${rcl_interfaces_TARGETS}
  rclcpp::rclcpp
  rcutils::rcutils
  ${rosbag2_storage_TARGETS}
  ${rosbag2_transport_TARGETS}
  rmw::rmw
)

add_executable(${PROJECT_NAME} ${RCC_SRCS} src/main.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(
  ament_cmake
  Qt${QT_VERSION_MAJOR}Core
  Qt${QT_VERSION_MAJOR}Gui
  Qt${QT_VERSION_MAJOR}Widgets
  rclcpp
  rcl_interfaces
  rcutils
  rosbag2_storage
  rosbag2_transport
  rmw)

if(BUILD_TESTING)
  # Parse .h headers as C++ rather than C.
  set(ament_cmake_cppcheck_LANGUAGE "c++")
  set(ament_cmake_uncrustify_ADDITIONAL_ARGS LANGUAGE CPP)
  # This package is also the root of its repository.  ament_copyright checks for
  # a CONTRIBUTING.md there, so only check the directories with source files.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_copyright REQUIRED)
  ament_copyright(include scripts src test tools)

  find_package(ament_cmake_gtest REQUIRED)

  find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Test)

  # Each test has its own main(), because it has to create a QApplication.
  function(swri_console_add_test name)
    # The tests don't need a display.
    ament_add_gtest(${name} test/${name}.cpp ENV QT_QPA_PLATFORM=offscreen)
    if(TARGET ${name})
      target_link_libraries(${name} ${PROJECT_NAME}_core Qt${QT_VERSION_MAJOR}::Test)
    endif()
  endfunction()

  swri_console_add_test(test_bag_reader)
  swri_console_add_test(test_console_master)
  swri_console_add_test(test_console_window)
  swri_console_add_test(test_log_database)
  swri_console_add_test(test_ros_thread)
  swri_console_add_test(test_rosout_log_loader)
  swri_console_add_test(test_theme)
endif()

ament_package()
