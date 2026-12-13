# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(qsim_adapter_host_tests LANGUAGES CXX)
enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(QCNODE_SOURCE_DIR "" CACHE PATH "QCNode 2.0 source with SDK custom-type extension")
set(QRB_CONTRACTS_SOURCE_DIR "" CACHE PATH "qrb_contracts with JointCommand")
set(QSIM_SOURCE_DIR "" CACHE PATH "qc-robotics/production/simulation")
set(JSON_INCLUDE_DIR "" CACHE PATH "Directory containing nlohmann/json.hpp")
option(QSIM_TEST_REAL_TRANSPORT "Link the installed QSim SDK and build the real sample" OFF)
option(QSIM_SANITIZE "Enable address and undefined behavior sanitizers" OFF)
if(QSIM_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()
foreach(path "${QCNODE_SOURCE_DIR}/include/QC/Common/QCString.hpp"
             "${QRB_CONTRACTS_SOURCE_DIR}/include/QRB/Memory/Control/JointCommandBufferDescriptor.hpp"
             "${QSIM_SOURCE_DIR}/qsim/cpp/include/qsim/fabric/session.hpp"
             "${JSON_INCLUDE_DIR}/nlohmann/json.hpp")
    if(NOT EXISTS "${path}")
        message(FATAL_ERROR "Missing dependency: ${path}. See docs/qsim_adapter.md")
    endif()
endforeach()
find_package(Protobuf REQUIRED)
find_package(Threads REQUIRED)
get_filename_component(QRB_ROOT ../.. ABSOLUTE)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/generated)
set(proto_srcs)
foreach(name state robot)
    set(src ${CMAKE_CURRENT_BINARY_DIR}/generated/qsim/v1/${name}.pb.cc)
    set(hdr ${CMAKE_CURRENT_BINARY_DIR}/generated/qsim/v1/${name}.pb.h)
    add_custom_command(OUTPUT ${src} ${hdr}
        COMMAND protobuf::protoc
        ARGS --cpp_out=${CMAKE_CURRENT_BINARY_DIR}/generated
             -I ${QSIM_SOURCE_DIR}/datacontract/proto
             ${QSIM_SOURCE_DIR}/datacontract/proto/qsim/v1/${name}.proto
        DEPENDS ${QSIM_SOURCE_DIR}/datacontract/proto/qsim/v1/${name}.proto
                ${QSIM_SOURCE_DIR}/datacontract/proto/qsim/v1/state.proto
        VERBATIM)
    list(APPEND proto_srcs ${src})
endforeach()
add_library(qsim_test_proto STATIC ${proto_srcs})
target_link_libraries(qsim_test_proto PUBLIC protobuf::libprotobuf)
target_include_directories(qsim_test_proto PUBLIC ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_library(qsim_test_node STATIC
    ${QRB_ROOT}/source/Node/qsim/QsimConverter.cpp
    ${QRB_ROOT}/source/Node/qsim/QsimAdapter.cpp
    ${QCNODE_SOURCE_DIR}/source/Node/Base/NodeFrameDescriptor.cpp
    ${QCNODE_SOURCE_DIR}/source/Infras/Memory/BufferDescriptor.cpp)
target_compile_definitions(qsim_test_node PRIVATE QRB_QSIM_TEST_TRANSPORT_ONLY)
target_include_directories(qsim_test_node PUBLIC ${QRB_ROOT}/include
    ${QRB_ROOT}/source/Node/qsim ${QCNODE_SOURCE_DIR}/include
    ${QRB_CONTRACTS_SOURCE_DIR}/include ${QSIM_SOURCE_DIR}/qsim/cpp/include ${JSON_INCLUDE_DIR})
target_link_libraries(qsim_test_node PUBLIC qsim_test_proto Threads::Threads)
target_compile_options(qsim_test_node PRIVATE -Wall -Wextra -Werror)
add_executable(qsim_adapter_test QsimAdapterTest.cpp)
target_link_libraries(qsim_adapter_test PRIVATE qsim_test_node)
add_test(NAME qsim_adapter COMMAND qsim_adapter_test)
set_tests_properties(qsim_adapter PROPERTIES TIMEOUT 30)

if(QSIM_TEST_REAL_TRANSPORT)
    find_package(QSim CONFIG REQUIRED)
    set(QSIM_TEST_ZENOH_LIBRARY "" CACHE FILEPATH "Optional library for a USE_SYSTEM_ZENOH SDK")
    if(QSIM_TEST_ZENOH_LIBRARY)
        target_link_libraries(qsim::fabric INTERFACE ${QSIM_TEST_ZENOH_LIBRARY})
    endif()
    # Use the same source with the production default transport. Registration is
    # compiled separately in the parent QCNode integration, not this host harness.
    add_executable(qsim_adapter_sample ${QRB_ROOT}/tests/sample/QsimAdapterSample.cpp)
    target_compile_definitions(qsim_adapter_sample PRIVATE QRB_QSIM_SAMPLE_INJECT_ZENOH)
    target_link_libraries(qsim_adapter_sample PRIVATE qsim_test_node qsim::fabric)
    add_executable(qsim_interop_peer QsimInteropPeer.cpp)
    target_link_libraries(qsim_interop_peer PRIVATE qsim::fabric)
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME qsim_real_zenoh COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/interop.py $<TARGET_FILE:qsim_interop_peer>
        $<TARGET_FILE:qsim_adapter_sample> ${QRB_ROOT})
    set_tests_properties(qsim_real_zenoh PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
endif()
