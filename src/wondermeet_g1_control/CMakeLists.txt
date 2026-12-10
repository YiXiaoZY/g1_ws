cmake_minimum_required(VERSION 3.16)
project(wondermeet_g1_control)

find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

find_path(
  MOSQUITTO_INCLUDE_DIR
  mosquitto.h
  REQUIRED
)

find_library(
  MOSQUITTO_LIBRARY
  NAMES mosquitto
  REQUIRED
)

# Unitree SDK2 根目录
if(
  DEFINED ENV{UNITREE_SDK2_ROOT}
  AND NOT "$ENV{UNITREE_SDK2_ROOT}" STREQUAL ""
)
  set(
    UNITREE_SDK2_ROOT
    "$ENV{UNITREE_SDK2_ROOT}"
    CACHE PATH
    "Path to Unitree SDK2"
  )
else()
  set(
    UNITREE_SDK2_ROOT
    "$ENV{HOME}/unitree_sdk2-main"
    CACHE PATH
    "Path to Unitree SDK2"
  )
endif()

message(
  STATUS
  "Using Unitree SDK2 from: ${UNITREE_SDK2_ROOT}"
)

set(
  UNITREE_SDK2_INCLUDE_DIR
  "${UNITREE_SDK2_ROOT}/include"
)

set(
  UNITREE_DDS_INCLUDE_DIR
  "${UNITREE_SDK2_ROOT}/thirdparty/include"
)

set(
  UNITREE_ARCH_LIBRARY_DIR
  "${UNITREE_SDK2_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}"
)

set(
  UNITREE_DDS_LIBRARY_DIR
  "${UNITREE_SDK2_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}"
)

set(
  UNITREE_SDK2_LIBRARY
  "${UNITREE_ARCH_LIBRARY_DIR}/libunitree_sdk2.a"
)

set(
  UNITREE_DDS_C_LIBRARY
  "${UNITREE_DDS_LIBRARY_DIR}/libddsc.so"
)

set(
  UNITREE_DDS_CXX_LIBRARY
  "${UNITREE_DDS_LIBRARY_DIR}/libddscxx.so"
)

foreach(
  REQUIRED_PATH
  "${UNITREE_SDK2_INCLUDE_DIR}"
  "${UNITREE_DDS_INCLUDE_DIR}"
  "${UNITREE_SDK2_LIBRARY}"
  "${UNITREE_DDS_C_LIBRARY}"
  "${UNITREE_DDS_CXX_LIBRARY}"
)
  if(NOT EXISTS "${REQUIRED_PATH}")
    message(
      FATAL_ERROR
      "Required Unitree SDK2 path not found: ${REQUIRED_PATH}"
    )
  endif()
endforeach()

add_executable(
  g1_control_node
  src/g1_control_node.cpp
)

target_compile_features(
  g1_control_node
  PUBLIC cxx_std_17
)

target_compile_options(
  g1_control_node
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

target_include_directories(
  g1_control_node
  PRIVATE
    ${MOSQUITTO_INCLUDE_DIR}
    ${UNITREE_SDK2_INCLUDE_DIR}
    ${UNITREE_DDS_INCLUDE_DIR}
    ${UNITREE_DDS_INCLUDE_DIR}/ddscxx
)

target_link_libraries(
  g1_control_node
  ${UNITREE_SDK2_LIBRARY}
  ${UNITREE_DDS_CXX_LIBRARY}
  ${UNITREE_DDS_C_LIBRARY}
  ${MOSQUITTO_LIBRARY}
  OpenSSL::Crypto
  nlohmann_json::nlohmann_json
  yaml-cpp
  Threads::Threads
)

set_target_properties(
  g1_control_node
  PROPERTIES
    BUILD_RPATH "${UNITREE_DDS_LIBRARY_DIR}"
    INSTALL_RPATH "${UNITREE_DDS_LIBRARY_DIR}"
)

install(
  TARGETS g1_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    launch
    config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()