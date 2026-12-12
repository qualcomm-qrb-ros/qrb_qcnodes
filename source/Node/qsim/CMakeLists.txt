# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.20)
if(NOT TARGET qsim::fabric)
    find_package(QSim CONFIG REQUIRED)
endif()
find_package(nlohmann_json 3.2.0 REQUIRED)
find_package(Threads REQUIRED)
if(NOT TARGET qrb_contracts::qrb_contracts)
    find_package(qrb_contracts CONFIG REQUIRED)
endif()

# OBJECT preserves the static NodeRegistrar when the parent links libQCNode.
add_library(QCNodeQsimAdapter OBJECT QsimAdapter.cpp QsimConverter.cpp)
target_compile_features(QCNodeQsimAdapter PUBLIC cxx_std_17)
set_target_properties(QCNodeQsimAdapter PROPERTIES POSITION_INDEPENDENT_CODE ON)
set(QRB_QSIM_QCNODE_INCLUDE_DIR "${PROJECT_SOURCE_DIR}/include" CACHE PATH "QCNode header root")
target_include_directories(QCNodeQsimAdapter PUBLIC
    ${QRB_QCNODES_ROOT}/include ${QRB_QSIM_QCNODE_INCLUDE_DIR})
target_link_libraries(QCNodeQsimAdapter PUBLIC QCNodeBase qrb_contracts::qrb_contracts
    qsim::fabric nlohmann_json::nlohmann_json Threads::Threads)
target_compile_options(QCNodeQsimAdapter PRIVATE -Wall -Wextra)
install(FILES ${QRB_QCNODES_ROOT}/include/QC/Node/QsimAdapter.hpp DESTINATION include/QC/Node)

# The parent may create its aggregate shared library after adding this directory.
function(qrb_link_qsim_adapter)
    if(TARGET QCNode)
        target_link_libraries(QCNode PRIVATE QCNodeQsimAdapter)
    endif()
endfunction()
cmake_language(DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL qrb_link_qsim_adapter)

option(QRB_QSIM_BUILD_SAMPLE "Build the standalone QSIM adapter sample" OFF)
if(QRB_QSIM_BUILD_SAMPLE)
    add_executable(qsim_adapter_sample ${QRB_QCNODES_ROOT}/tests/sample/QsimAdapterSample.cpp)
    target_link_libraries(qsim_adapter_sample PRIVATE QCNodeQsimAdapter)
    install(TARGETS qsim_adapter_sample DESTINATION bin)
endif()
