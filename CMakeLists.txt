cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME HandoverRobogamiController)
set(PROJECT_DESCRIPTION "Robogami arm on the shin picks a ball up from the ground and hands it over")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

find_description_package(torso_description)

add_subdirectory(src)

# The ball description is used from the source tree
set(BALL_DESCRIPTION_PATH "${CMAKE_CURRENT_SOURCE_DIR}/description")
# Shapes fitted to the workspaces (workspace_robogami_controller's scripts/fit_shapes.py), shown in the GUI
set(WORKSPACE_SHAPES_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../workspace_robogami_controller/results/workspace_shapes.json"
    CACHE FILEPATH "workspace_shapes.json of workspace_robogami_controller")
configure_file(etc/HandoverRobogamiController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/HandoverRobogamiController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/HandoverRobogamiController.yaml"
        DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")
