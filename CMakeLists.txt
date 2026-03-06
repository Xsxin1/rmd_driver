cmake_minimum_required(VERSION 3.20)
project(rmd_driver)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# set(PARAM_GEN_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/script/generate_param.py)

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

# add_custom_target(Param 
#                   COMMAND  echo "Param task start"
#                   COMMAND  python ${PARAM_GEN_SCRIPT}
#                   WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
#                  )
# add_dependencies(${PROJECT_NAME} Param)


rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rmd_driver::ControlNode
  EXECUTABLE control_node
)

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
  script
)

