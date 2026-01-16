cmake_minimum_required(VERSION 3.8)
project(usb_can)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################
find_library(USBCAN_LIB usbcan REQUIRED)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_include_directories(${PROJECT_NAME} PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} 
    ${USBCAN_LIB}
  )


rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN usb_can::ControlNode
  EXECUTABLE control_node
)

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)

