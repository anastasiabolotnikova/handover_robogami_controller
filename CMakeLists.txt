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

find_package(mc_robogami REQUIRED)
find_description_package(person_description)

add_subdirectory(src)

# The ball description is used from the source tree
set(BALL_DESCRIPTION_PATH "${CMAKE_CURRENT_SOURCE_DIR}/description")
# Shapes fitted to the workspaces (workspace_robogami_controller's scripts/fit_shapes.py), shown in the GUI: as
# installed by workspace_robogami_controller, else from its source next to this one
set(WORKSPACE_SHAPES_FILE_DEFAULT "${CMAKE_INSTALL_PREFIX}/share/workspace_robogami_controller/workspace_shapes.json")
if(NOT EXISTS "${WORKSPACE_SHAPES_FILE_DEFAULT}")
  set(WORKSPACE_SHAPES_FILE_DEFAULT "${CMAKE_CURRENT_SOURCE_DIR}/../workspace_robogami_controller/results/workspace_shapes.json")
endif()
set(WORKSPACE_SHAPES_FILE "${WORKSPACE_SHAPES_FILE_DEFAULT}" CACHE FILEPATH "workspace_shapes.json of workspace_robogami_controller")
if(NOT EXISTS "${WORKSPACE_SHAPES_FILE}")
  message(WARNING "No workspace_shapes.json (WORKSPACE_SHAPES_FILE): the GUI shows no workspace shape")
endif()
configure_file(etc/HandoverRobogamiController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/HandoverRobogamiController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/HandoverRobogamiController.yaml"
        DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")
