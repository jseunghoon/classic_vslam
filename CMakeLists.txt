cmake_minimum_required(VERSION 3.14)

project(MyProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)


# yaml-cpp
find_package(yaml-cpp REQUIRED)

# GoogleTest
include(FetchContent)

FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
)

FetchContent_MakeAvailable(googletest)

enable_testing()

# file(GLOB_RECURSE SRC_FILES "src/*.cc")

# add_library(core ${SRC_FILES})

# target_include_directories(core
#     PUBLIC
#         ${PROJECT_SOURCE_DIR}/include
# )

# 라이브러리 생성
add_library(config_loader
    src/config_loader.cc
)

target_include_directories(config_loader PUBLIC include)
target_link_libraries(config_loader PUBLIC yaml-cpp)

# 테스트 실행 파일
add_executable(test_config_loader
    test/test_config_loader.cc
)

target_link_libraries(test_config_loader
    config_loader
    gtest_main
)

include(GoogleTest)
gtest_discover_tests(test_config_loader)

find_package(Pangolin REQUIRED)
find_package(OpenGL REQUIRED)

# -------------------------
# Library
# -------------------------

add_library(pointcloud_viewer
    src/pointcloud_viewer.cc
)

target_include_directories(pointcloud_viewer PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# 변수 값을 터미널에 출력
message("Pangolin_LIBRARIES: ${Pangolin_LIBRARIES}")
message("OPENGL_LIBRARIES: ${OPENGL_LIBRARIES}")

# 1. 인클루드 경로 확인 (헤더 파일 위치)
message(STATUS "Pangolin_INCLUDE_DIRS: ${Pangolin_INCLUDE_DIRS}")

# 2. 특정 타겟(예: pango_display)의 실제 파일 위치 확인
# (CMake 3.19+ 버전에서 생성 시점에 확인 가능)
get_target_property(PANGO_LOCATION pango_display LOCATION)
message(STATUS "pango_display location: ${PANGO_LOCATION}")

target_link_libraries(pointcloud_viewer PUBLIC
    #pangolin
    ${Pangolin_LIBRARIES}
    ${OPENGL_LIBRARIES}
)

# # ⭐ 이 부분을 수정
# if(TARGET Pangolin::pangolin)
#     target_link_libraries(pointcloud_viewer PUBLIC Pangolin::pangolin)
# else()
#     target_link_libraries(pointcloud_viewer PUBLIC pangolin)
# endif()

# -------------------------
# Test executable
# -------------------------
add_executable(test_pointcloud_viewer
    test/test_pointcloud_viewer.cc
)

target_include_directories(test_pointcloud_viewer PUBLIC
    include
)

target_link_libraries(test_pointcloud_viewer
    pointcloud_viewer
    ${Pangolin_LIBRARIES}
    ${OPENGL_LIBRARIES}
)

find_package(OpenCV REQUIRED)

add_executable(test_sequence_reader 
    test/test_sequence_reader.cc
)

target_link_libraries(test_sequence_reader 
    ${OpenCV_LIBS}
)

add_executable(test_orb 
    test/test_orb.cc
)

target_include_directories(test_orb
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(test_orb 
    ${OpenCV_LIBS}
    pointcloud_viewer
)