// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "qsim/fabric/session.hpp"
#include "qsim/v1/robot.pb.h"
#include "qsim/v1/state.pb.h"
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

// Test peer only, NOT a physics simulator. Check the bytes received from the
// separate TX sample process, and publish states to the separate RX process.
int main()
{
    namespace F = qsim::fabric;
    namespace W = datacontract::qsim::v1;
    try
    {
        F::FabricConfig config;
        config.multicast = false;
        config.listen = { "tcp/127.0.0.1:17447" };
        F::FabricSession session( config );
        session.open();
        std::atomic<bool> received{ false }, invalid{ false };
        W::JointCommand expected;
        expected.set_robot_name( "arm" );
        expected.set_seq( 1 );
        expected.set_mode( W::JointCommand::POSITION );
        auto *a = expected.add_targets();
        a->set_name( "a" );
        a->set_position( 1.0f );
        auto *b = expected.add_targets();
        b->set_name( "b" );
        b->set_position( 0.0f );
        const auto expectedBytes = expected.SerializeAsString();
        if ( expectedBytes.find( '\0' ) == std::string::npos ) return 2;
        auto sub = session.transport().declare_subscriber(
                "qsim/arm/arm/joint_cmd",
                [&]( std::string_view bytes ) {
                    W::JointCommand command;
                    if ( bytes != expectedBytes ||
                         !command.ParseFromArray( bytes.data(), static_cast<int>( bytes.size() ) ) )
                    {
                        invalid = true;
                        return;
                    }
                    std::cout << "COMMAND_BYTES_OK length=" << bytes.size() << '\n';
                    received = true;
                },
                F::profile_for( F::QoS::EVENT ) );
        auto channel = session.channel<W::JointState>( "qsim/arm/joint_states" );
        W::JointState state;
        state.set_tick_id( 42 );
        state.set_sim_time( 1.0 );
        auto *j = state.add_joints();
        j->set_name( "b" );
        j->set_position( 2.0f );
        j = state.add_joints();
        j->set_name( "a" );
        j->set_position( 1.0f );
        if ( state.SerializeAsString().find( '\0' ) == std::string::npos ) return 2;
        std::cout << "READY" << std::endl;
        for ( int i = 0; i < 80; ++i )
        {
            channel.publish( state );
            std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
        }
        sub->undeclare();
        sub.reset();
        session.close();
        return received && !invalid ? 0 : 1;
    }
    catch ( const std::exception &e )
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
