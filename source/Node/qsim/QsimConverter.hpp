// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#pragma once
#include "QRB/Memory/Control/JointCommandBufferDescriptor.hpp"
#include "QRB/Memory/Sensor/JointStateBufferDescriptor.hpp"
#include "qsim/v1/robot.pb.h"
#include "qsim/v1/state.pb.h"
#include <string>
#include <vector>

namespace QC
{
namespace Node
{
namespace Qsim
{
namespace Wire = datacontract::qsim::v1;
struct Mapping
{
    std::string robot;
    std::string frameId;
    std::vector<std::string> joints;
};
// Reject invalid inputs before mutating the output. Commands must contain the
// exact configured joint set. States may include other joints (e.g. a gripper).
bool Encode( const QRB::Memory::JointCommandBufferDescriptor_t &input, const Mapping &mapping,
             uint64_t sequence, Wire::JointCommand &output );
bool Decode( const Wire::JointState &input, const Mapping &mapping, uint64_t timestampNs,
             QRB::Memory::JointStateBufferDescriptor_t &output );
bool SimTimestamp( double simTime, uint64_t epochNs, uint64_t &timestampNs );
bool StateBufferFits( const QRB::Memory::JointStateBufferDescriptor_t &buffer, size_t count );
bool ValidMapping( const Mapping &mapping );
}   // namespace Qsim
}   // namespace Node
}   // namespace QC
