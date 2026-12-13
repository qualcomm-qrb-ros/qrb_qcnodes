// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "QsimConverter.hpp"
#include <cmath>
#include <cstring>
#include <limits>
#include <new>
#include <unordered_map>
#include <unordered_set>

namespace QC
{
namespace Node
{
namespace Qsim
{
namespace
{
bool Name( const std::string &name )
{
    return !name.empty() && name.size() <= 63 && name.find( '\0' ) == std::string::npos;
}
}   // namespace
bool ValidMapping( const Mapping &m )
{
    if ( !Name( m.robot ) || !Name( m.frameId ) || m.joints.empty() || m.joints.size() > 256 )
        return false;
    std::unordered_set<std::string> names;
    for ( const auto &name : m.joints )
        if ( !Name( name ) || !names.insert( name ).second ) return false;
    return true;
}

bool StateBufferFits( const QRB::Memory::JointStateBufferDescriptor_t &b, size_t count )
{
    if ( count == 0 || count > 256 || !b.pBuf || b.offset > b.size ) return false;
    const size_t bytes = count * sizeof( QRB::Memory::JointState_t );
    return bytes <= b.size - b.offset && b.GetDataPtr() &&
           reinterpret_cast<uintptr_t>( b.GetDataPtr() ) % alignof( QRB::Memory::JointState_t ) ==
                   0;
}

bool SimTimestamp( double time, uint64_t epoch, uint64_t &stamp )
{
    if ( !std::isfinite( time ) || time < 0 || epoch == 0 ) return false;
    const long double ns = std::round( static_cast<long double>( time ) * 1000000000.0L );
    // Strict bound avoids an out-of-range cast even on platforms where long
    // double has only double precision (UINT64_MAX may round to 2^64).
    if ( ns < 0 || ns >= static_cast<long double>( std::numeric_limits<uint64_t>::max() - epoch ) )
        return false;
    stamp = epoch + static_cast<uint64_t>( ns );
    return true;
}

bool Encode( const QRB::Memory::JointCommandBufferDescriptor_t &in, const Mapping &m, uint64_t seq,
             Wire::JointCommand &out )
{
    if ( !ValidMapping( m ) || in.mode != QRB::Memory::JointCommandMode::POSITION ||
         in.jointCount != m.joints.size() )
        return false;
    std::unordered_map<std::string, double> values;
    for ( uint32_t i = 0; i < in.jointCount; ++i )
    {
        const auto *joint = in.GetJointPtr( i );
        if ( !joint ) return false;
        const std::string name( joint->name.CStr(), strnlen( joint->name.CStr(), 64 ) );
        if ( !Name( name ) || !std::isfinite( joint->position ) ||
             std::abs( joint->position ) > std::numeric_limits<float>::max() ||
             !values.emplace( name, joint->position ).second )
            return false;
    }
    Wire::JointCommand result;
    result.set_robot_name( m.robot );
    result.set_mode( Wire::JointCommand::POSITION );
    result.set_seq( seq );
    // tick_id=0: no simulation tick is claimed by this asynchronous command.
    for ( const auto &name : m.joints )
    {
        const auto it = values.find( name );
        if ( it == values.end() ) return false;
        auto *target = result.add_targets();
        target->set_name( name );
        target->set_position( static_cast<float>( it->second ) );
    }
    out.Swap( &result );
    return true;
}

bool Decode( const Wire::JointState &in, const Mapping &m, uint64_t stamp,
             QRB::Memory::JointStateBufferDescriptor_t &out )
{
    if ( !ValidMapping( m ) || !StateBufferFits( out, m.joints.size() ) ||
         !std::isfinite( in.sim_time() ) || in.sim_time() < 0 || in.joints_size() > 4096 )
        return false;
    std::unordered_map<std::string, float> values;
    for ( const auto &j : in.joints() )
        if ( !Name( j.name() ) || !std::isfinite( j.position() ) ||
             !values.emplace( j.name(), j.position() ).second )
            return false;
    for ( const auto &name : m.joints )
        if ( values.find( name ) == values.end() ) return false;
    auto *data = static_cast<QRB::Memory::JointState_t *>( out.GetDataPtr() );
    for ( size_t i = 0; i < m.joints.size(); ++i )
    {
        auto *joint = new ( data + i ) QRB::Memory::JointState_t{};
        (void) joint->name.Assign( m.joints[i].c_str() );
        joint->position = values.at( m.joints[i] );
        joint->velocity = std::numeric_limits<double>::quiet_NaN();
        joint->effort = std::numeric_limits<double>::quiet_NaN();
    }
    (void) out.frameId.Assign( m.frameId.c_str() );
    out.timestampNs = stamp;
    out.jointCount = static_cast<uint32_t>( m.joints.size() );
    out.validSize = out.CalcBufferSize( out.jointCount );
    return true;
}
}   // namespace Qsim
}   // namespace Node
}   // namespace QC
