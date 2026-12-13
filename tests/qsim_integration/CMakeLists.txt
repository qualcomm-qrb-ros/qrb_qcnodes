# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.20)
project(qsim_factory_integration LANGUAGES CXX)
enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(QCNODE_SOURCE_DIR "" CACHE PATH "QCNode 2.0 with SDK custom-type patch")
set(QRB_CONTRACTS_SOURCE_DIR "" CACHE PATH "Companion qrb_contracts source")
get_filename_component(QRB_QCNODES_ROOT ../.. ABSOLUTE)
set(QRB_QSIM_QCNODE_INCLUDE_DIR ${QCNODE_SOURCE_DIR}/include CACHE PATH "QCNode headers")
set(QRB_QSIM_BUILD_SAMPLE ON CACHE BOOL "Build production sample")
find_package(Threads REQUIRED)
find_package(nlohmann_json 3.2.0 REQUIRED)
find_package(QSim CONFIG REQUIRED)
set(QSIM_TEST_ZENOH_LIBRARY "" CACHE FILEPATH "Optional library for a USE_SYSTEM_ZENOH SDK")
if(QSIM_TEST_ZENOH_LIBRARY)
    target_link_libraries(qsim::fabric INTERFACE ${QSIM_TEST_ZENOH_LIBRARY})
endif()
add_subdirectory(${QRB_CONTRACTS_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR}/contracts)
# Compile the real framework factory, frame, memory and logger implementations.
# This small host parent excludes unrelated hardware nodes; it is not a board image.
add_library(QCNodeBase STATIC
    ${QCNODE_SOURCE_DIR}/source/Node/Base/QCNodeFactory.cpp
    ${QCNODE_SOURCE_DIR}/source/Node/Base/NodeFrameDescriptor.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Memory/BufferDescriptor.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Log/Logger.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Log/QCLoggerRegistry.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Log/LoggerBackendStdout.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Log/LoggerUser.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Log/LoggerBackendSysLog_Linux.cpp)
target_include_directories(QCNodeBase PUBLIC ${QCNODE_SOURCE_DIR}/include)
target_link_libraries(QCNodeBase PUBLIC Threads::Threads ${CMAKE_DL_LIBS} nlohmann_json::nlohmann_json)
add_subdirectory(${QRB_QCNODES_ROOT}/source/Node/qsim ${CMAKE_CURRENT_BINARY_DIR}/adapter)
# Created after add_subdirectory: exercises the deferred production linkage.
add_library(QCNode SHARED)
add_executable(qsim_factory_test FactoryTest.cpp)
target_include_directories(qsim_factory_test PRIVATE ${QRB_QCNODES_ROOT}/include ${QCNODE_SOURCE_DIR}/include)
target_link_libraries(qsim_factory_test PRIVATE QCNode)
add_test(NAME qsim_factory COMMAND qsim_factory_test)
