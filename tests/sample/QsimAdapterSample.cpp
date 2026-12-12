// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "QC/Node/NodeFrameDescriptor.hpp"
#include "QC/Node/QsimAdapter.hpp"
#include "QRB/Memory/Control/JointCommandBufferDescriptor.hpp"
#include "QRB/Memory/Sensor/JointStateBufferDescriptor.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <thread>
#ifdef QRB_QSIM_SAMPLE_INJECT_ZENOH
#include "qsim/fabric/transport.hpp"
#endif

// Host sample: application-owned aligned storage. A cross-process/device graph
// must replace this storage with the platform's mapped DMA allocator.
int main( int argc, char **argv )
{
    if ( argc < 3 )
    {
        std::cerr << "Usage: qsim_adapter_sample CONFIG.json SECONDS [POSITION ...]\n";
        return 2;
    }
    try
    {
        std::ifstream file( argv[1] );
        nlohmann::json root;
        file >> root;
        const auto &c = root.at( "static" );
        const auto names = c.at( "joint_names" ).get<std::vector<std::string>>();
        const auto slot = c.value( "buffer_slot", 0u );
        const bool rx = c.at( "direction" ) == "rx";
        const double seconds = std::stod( argv[2] );
        if ( !std::isfinite( seconds ) || seconds <= 0 || seconds > 3600 )
            throw std::runtime_error( "SECONDS must be in (0,3600]" );
        if ( !rx && argc != static_cast<int>( names.size() ) + 3 )
            throw std::runtime_error( "TX needs one explicit position per configured joint" );
        // Storage outlives the node, including exception unwinding.
        std::vector<QRB::Memory::JointState_t> states( names.size() );
        std::vector<QRB::Memory::JointCommand_t> targets( names.size() );
        QRB::Memory::JointStateBufferDescriptor_t state;
        QRB::Memory::JointCommandBufferDescriptor_t command;
#ifdef QRB_QSIM_SAMPLE_INJECT_ZENOH
        QC::Node::QsimAdapter node(
                [] { return std::make_unique<qsim::fabric::ZenohTransport>(); } );
#else
        QC::Node::QsimAdapter node;
#endif
        QC::QCNodeInit_t init;
        init.config = root.dump();
        if ( rx )
        {
            if ( c.at( "output_buffer_ids" ) != nlohmann::json::array( { 0 } ) )
                throw std::runtime_error( "sample RX requires output_buffer_ids=[0]" );
            state.pBuf = reinterpret_cast<uint8_t *>( states.data() );
            state.size = states.size() * sizeof( states[0] );
            init.buffers = { state };
            init.callback = [&]( const QC::QCNodeEventInfo_t &e ) {
                std::cout << "state stamp_ns=" << state.timestampNs;
                for ( const auto &j : states )
                    std::cout << ' ' << j.name.CStr() << '=' << j.position;
                std::cout << '\n';
                if ( node.ProcessFrameDescriptor( e.frameDesc ) != QC::QC_STATUS_OK )
                    std::cerr << "buffer return failed\n";
            };
        }
        if ( node.Initialize( init ) != QC::QC_STATUS_OK )
            throw std::runtime_error( "invalid configuration/buffers" );
        if ( node.Start() != QC::QC_STATUS_OK ) throw std::runtime_error( "Fabric start failed" );
        if ( !rx )
        {
            for ( size_t i = 0; i < names.size(); ++i )
            {
                if ( targets[i].name.Assign( names[i].c_str() ) != QC::QC_STATUS_OK )
                    throw std::runtime_error( "joint name too long" );
                targets[i].position = std::stod( argv[i + 3] );
            }
            command.pBuf = reinterpret_cast<uint8_t *>( targets.data() );
            command.size = targets.size() * sizeof( targets[0] );
            command.validSize = command.size;
            command.jointCount = static_cast<uint32_t>( targets.size() );
            command.mode = QRB::Memory::JointCommandMode::POSITION;
            command.timestampNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::system_clock::now().time_since_epoch() )
                                          .count();
            QC::Node::NodeFrameDescriptor frame( slot + 1 );
            frame.SetBuffer( slot, command );
            // Give peers time to discover each other; a local publish is not an ACK.
            std::this_thread::sleep_for( std::chrono::seconds( 1 ) );
            if ( node.ProcessFrameDescriptor( frame ) != QC::QC_STATUS_OK )
                throw std::runtime_error( "command rejected/publish failed" );
            std::cout << "Position command published locally (no execution ACK).\n";
        }
        std::this_thread::sleep_for( std::chrono::duration<double>( seconds ) );
        if ( node.Stop() != QC::QC_STATUS_OK || node.DeInitialize() != QC::QC_STATUS_OK )
            throw std::runtime_error( "shutdown failed" );
        return 0;
    }
    catch ( const std::exception &e )
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
