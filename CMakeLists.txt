cmake_minimum_required(VERSION 3.25)
project(srf_cartographer VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_cartographer_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_cartographer_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_tf::srf_tf (TF buffer, listener, broadcasters): from the parent project, or a srf-tf checkout next to this repo.
if(NOT TARGET srf_tf::srf_tf)
  set(SRF_TF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-tf" CACHE PATH "srf-tf checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_TF_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_TF_DIR} srf_tf_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_tf GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-tf.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_tf)
  endif()
endif()

# srf_point_cloud_reconstruction (TSDF + mesher: the mesh written into surface.ply on save): from the parent project, or a checkout next to this repo.
if(NOT TARGET srf_point_cloud_reconstruction::srf_point_cloud_reconstruction)
  set(SRF_POINT_CLOUD_RECONSTRUCTION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-point-cloud-reconstruction" CACHE PATH "srf-point-cloud-reconstruction checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_POINT_CLOUD_RECONSTRUCTION_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_POINT_CLOUD_RECONSTRUCTION_DIR} srf_point_cloud_reconstruction_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_point_cloud_reconstruction GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_point_cloud_reconstruction)
  endif()
endif()

# srf_map::srf_map (map files, map markers): from the parent project, or a srf-map checkout next to this repo.
if(NOT TARGET srf_map::srf_map)
  set(SRF_MAP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-map" CACHE PATH "srf-map checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_MAP_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_MAP_DIR} srf_map_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_map GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-map.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_map)
  endif()
endif()

option(SRF_CARTOGRAPHER_BUILD_TESTS "Build srf_cartographer tests" ${_srf_cartographer_tests_default})

# 2D SLAM in the style of cartographer_ros: scan matching against a probability grid, map -> odom TF, mapping / localization modes.
add_library(srf_cartographer STATIC
  src/nodes/cartographer_node.cpp
  src/nodes/map_merge_node.cpp
  src/hole_filling.cpp
  src/map_merge.cpp
  src/map_mesh.cpp
  src/plugins/builtin_plugins.cpp
  src/plugins/loop_closers.cpp
  src/plugins/matchers.cpp
  src/plugins/matcher_opencl.cpp  # GPU matcher — compiled only when srf_engine has OpenCL (SRF_ENGINE_HAS_OPENCL)
  src/plugins/refiners.cpp
  src/plugins/samplers.cpp
  src/plugins/submaps.cpp
  src/place_recognition.cpp
  src/pose_graph.cpp
  src/probability_grid.cpp
  src/scan_matcher.cpp
  src/visual_odometry.cpp
)
add_library(srf_cartographer::srf_cartographer ALIAS srf_cartographer)
target_include_directories(srf_cartographer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_cartographer PUBLIC srf_engine::srf_engine srf_tf::srf_tf srf_map::srf_map PRIVATE srf_point_cloud_reconstruction::srf_point_cloud_reconstruction)
target_compile_options(srf_cartographer PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_CARTOGRAPHER_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_cartographer_tests
    tests/test_cartographer.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_cartographer_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_cartographer_tests PRIVATE srf_cartographer::srf_cartographer srf_map::srf_map)
  target_compile_options(srf_cartographer_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_cartographer_tests COMMAND srf_cartographer_tests)
endif()

install(TARGETS srf_cartographer ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
