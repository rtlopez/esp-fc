cmake_minimum_required(VERSION 3.22)
project(espfc_sitl_plugin CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gz-cmake3 REQUIRED)
gz_find_package(gz-sim8 REQUIRED)
gz_find_package(gz-plugin2 REQUIRED COMPONENTS register)

set(ESPFC_HAL_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../../lib/Hal/include" CACHE PATH "Directory containing Hal/Sitl/Protocol.hpp")
if(NOT EXISTS "${ESPFC_HAL_INCLUDE}/Hal/Sitl/Protocol.hpp")
  message(FATAL_ERROR "Hal/Sitl/Protocol.hpp not found in ESPFC_HAL_INCLUDE=${ESPFC_HAL_INCLUDE}")
endif()

add_library(EspFcSitlPlugin SHARED EspFcSitlPlugin.cpp)
target_include_directories(EspFcSitlPlugin PRIVATE "${ESPFC_HAL_INCLUDE}")
target_compile_options(EspFcSitlPlugin PRIVATE -Wall -Wextra)
target_link_libraries(EspFcSitlPlugin PRIVATE gz-sim8::gz-sim8 gz-plugin2::gz-plugin2)
