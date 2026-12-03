cmake_minimum_required(VERSION 3.16)
project(teknic_motor_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(THREADS_PREFER_PTHREAD_FLAG ON)

find_package(Threads REQUIRED)
# find_package(CMAKE_DL_LIBS REQUIRED)
# add_compile_options(-pthread)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(
  include
  include/inc
  include/inc/inc-private
  include/inc/inc-private/linux
  include/inc/inc-private/sFound
  include/inc/inc-pub
  include/LibINI/inc
  include/LibLinuxOS/inc
  include/LibXML/inc
  ${Threads_INCLUDE_DIRS}
)

add_executable(trash_bot_motor_controller
  src/trash_bot_motor_controller/trash_bot_motor_controller.cpp
)

add_executable(Example-GPIO
  src/SDK_Examples/Example-GPIO/Example-GPIO.cpp
)

add_executable(Example-Homing
  src/SDK_Examples/Example-Homing/Example-Homing.cpp
)

add_executable(Example-Motion
  src/SDK_Examples/Example-Motion/Example-Motion.cpp
)

add_executable(Example-MultiThreaded
  src/SDK_Examples/Example-MultiThreaded/Example-MultiThreaded.cpp
  src/SDK_Examples/Example-MultiThreaded/Axis.cpp
  src/SDK_Examples/Example-MultiThreaded/Supervisor.cpp
)

add_executable(Example-SingleThreaded
  src/SDK_Examples/Example-SingleThreaded/Example-SingleThreaded.cpp
  src/SDK_Examples/Example-SingleThreaded/Axis.cpp
)

add_executable(Example-StatusAlerts
  src/SDK_Examples/Example-StatusAlerts/Example-StatusAlerts.cpp
)

add_executable(HelloWorld
  src/SDK_Examples/HelloWorld/HelloWorld.cpp
)

add_library(LibINI
  src/LibINI/src/dictionary.cpp
  src/LibINI/src/iniparser.cpp
)

add_library(LibLinuxOS
  src/LibLinuxOS/src/tekEventsLinux.cpp
  src/LibLinuxOS/src/tekThreadsLinux.cpp

  src/LibLinuxOS/src/version.cpp
)

add_library(LibXML
  src/LibXML/src/ErrCodeStr.cpp
  src/LibXML/src/pugixml.cpp
)

add_library(sFoundation
  src/sFoundation/src/converterLib.cpp
  src/sFoundation/src/cpmAPI.cpp
  src/sFoundation/src/cpmClassImpl.cpp
  src/sFoundation/src/iscAPI.cpp
  src/sFoundation/src/lnkAccessCommon.cpp
  src/sFoundation/src/meridianNet.cpp
  src/sFoundation/src/netCmdAPI.cpp
  src/sFoundation/src/netCoreFmt.cpp
  src/sFoundation/src/SerialEx.cpp
  src/sFoundation/src/sysClassImpl.cpp
  src/sFoundation/src-linux/lnkAccessLinux.cpp
  src/sFoundation/src-linux/SerialLinux.cpp
)

target_link_libraries(sFoundation LibINI LibLinuxOS LibXML Threads::Threads ${CMAKE_DL_LIBS})

ament_target_dependencies(trash_bot_motor_controller rclcpp geometry_msgs)
target_link_libraries(Example-GPIO sFoundation)
target_link_libraries(Example-Homing sFoundation)
target_link_libraries(Example-Motion sFoundation)
target_link_libraries(Example-MultiThreaded sFoundation)
target_link_libraries(Example-SingleThreaded sFoundation)
target_link_libraries(Example-StatusAlerts sFoundation)
target_link_libraries(HelloWorld sFoundation)


install(TARGETS trash_bot_motor_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(controller_config_test test/test_controller_config.cpp)
  target_include_directories(controller_config_test PRIVATE src/trash_bot_motor_controller)
endif()
ament_package()
