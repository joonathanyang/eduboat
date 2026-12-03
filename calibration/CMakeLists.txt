cmake_minimum_required(VERSION 3.10)
project(calibration)

#For debugging
option(ENABLE_SANITIZERS "Bygg med AddressSanitizer och UBSan" OFF)

if(ENABLE_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

#flags and clangd
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#find dependencies
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)

#exacutable needs acess to
set(SOURCES
    src/calibrationMag.cpp
    src/main.cpp)

#add exacutable
add_executable(main ${SOURCES})

#include and link libraries
target_link_libraries(main
  Eigen3::Eigen
  Ceres::ceres
)

#include own header files
target_include_directories(main PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
