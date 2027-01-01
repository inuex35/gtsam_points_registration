# The main library can still be used with older versions of GTSAM.
if(NOT GTSAM_POINTS_USE_REGISTRATION_FACTOR)
  message(FATAL_ERROR "LiDAR SLAM requires a GTSAM build with RegistrationFactor and SmartGeometryFactor. RegistrationFactor.h is missing.")
endif()
if(NOT EXISTS "${GTSAM_INCLUDE_DIR}/gtsam/slam/SmartGeometryFactor.h")
  # An explicit local source tree is also supported during factor development.
  set(smart_header "${GTSAM_POINTS_REGISTRATION_SOURCE}/gtsam/slam/SmartGeometryFactor.h")
  if(NOT GTSAM_POINTS_REGISTRATION_SOURCE OR NOT EXISTS "${smart_header}")
    message(FATAL_ERROR "LiDAR SLAM requires a GTSAM build with gtsam/slam/SmartGeometryFactor.h.")
  endif()
  configure_file("${smart_header}" "${CMAKE_CURRENT_BINARY_DIR}/include/gtsam/slam/SmartGeometryFactor.h" COPYONLY)
  include_directories("${CMAKE_CURRENT_BINARY_DIR}/include")
endif()
if(registration_dir)
  include_directories("${PROJECT_BINARY_DIR}/registration")
endif()

find_package(TBB REQUIRED)
find_package(OpenMP REQUIRED)
# The Python launchers and tests look for executables in slam/build.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/build")
add_executable(scan_map scan_map.cpp lidar_ba.cpp)
add_executable(prepare_kitti prepare_kitti.cpp)
add_executable(slam main.cpp planes.cpp)
foreach(target scan_map prepare_kitti slam)
  target_link_libraries(${target} PRIVATE gtsam_points OpenMP::OpenMP_CXX TBB::tbb)
endforeach()
add_custom_target(slam_examples DEPENDS scan_map prepare_kitti slam)

foreach(dim 2 3)
  add_executable(test_smart_${dim} EXCLUDE_FROM_ALL test_smart_geometry.cpp)
  target_compile_definitions(test_smart_${dim} PRIVATE SMART_DIM=${dim})
  target_link_libraries(test_smart_${dim} PRIVATE gtsam)
endforeach()
add_custom_target(check_smart_geometry
  COMMAND test_smart_2
  COMMAND test_smart_3
  DEPENDS test_smart_2 test_smart_3)
