include(FetchContent)
find_package(PNG REQUIRED)
FetchContent_Declare(iridescence
  GIT_REPOSITORY https://github.com/koide3/iridescence.git
  GIT_TAG 839cdc62a9abe0cffa2712b279c14185a34cc4c9
  GIT_SUBMODULES thirdparty/imgui thirdparty/implot thirdparty/ImGuizmo thirdparty/portable-file-dialogs
  UPDATE_DISCONNECTED TRUE
)
FetchContent_MakeAvailable(iridescence)
add_executable(slam_viewer slam/viewer.cpp)
target_link_libraries(slam_viewer PRIVATE iridescence)
set_target_properties(slam_viewer PROPERTIES OUTPUT_NAME viewer
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/slam/build")
# view.sh runs from slam/build. Make shaders available without installing.
file(COPY "${iridescence_SOURCE_DIR}/data" DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}/slam/build")
