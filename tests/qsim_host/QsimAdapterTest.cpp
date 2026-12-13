// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "QC/Node/QsimAdapter.hpp"
#include "QC/Node/NodeFrameDescriptor.hpp"
#include "QsimConverter.hpp"
#include "qsim/fabric/transport.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <thread>

#define CHECK( c )                                                                                 \
    do                                                                                             \
    {                                                                                              \
        if ( !( c ) )                                                                              \
        {                                                                                          \
            std::cerr << "line " << __LINE__ << ": " #c "\n";                                      \
            std::abort();                                                                          \
        }                                                                                          \
    } while ( 0 )
using namespace QC;
using namespace QC::Node;
using namespace QRB::Memory;
using Json = nlohmann::json;
namespace Wire = datacontract::qsim::v1;
using namespace std::chrono_literals;

struct Bus
{
    std::mutex mutex;
    qsim::fabric::SampleCallback receive;
    std::string published, key;
    std::atomic<bool> failOpen{ false }, failPut{ false };
    std::atomic<int> opens{ 0 }, closes{ 0 };
    void Send( const std::string &bytes )
    {
        qsim::fabric::SampleCallback cb;
        {
            std::lock_guard<std::mutex> lock( mutex );
            cb = receive;
        }
        if ( cb ) cb( bytes );
    }
};
class FakeTransport : public qsim::fabric::Transport
{
    struct Handle : qsim::fabric::SubscriberHandle
    {
        std::shared_ptr<Bus> bus;
        explicit Handle( std::shared_ptr<Bus> b ) : bus( std::move( b ) ) {}
        ~Handle() override { undeclare(); }
        void undeclare() override
        {
            std::lock_guard<std::mutex> lock( bus->mutex );
            bus->receive = {};
        }
    };
    std::shared_ptr<Bus> bus;
    bool open_ = false;

public:
    explicit FakeTransport( std::shared_ptr<Bus> b ) : bus( std::move( b ) ) {}
    void open( const qsim::fabric::FabricConfig & ) override
    {
        if ( bus->failOpen ) throw std::runtime_error( "open" );
        open_ = true;
        ++bus->opens;
    }
    void close() override
    {
        if ( open_ ) ++bus->closes;
        open_ = false;
    }
    bool is_open() const override { return open_; }
    void put( std::string_view key, std::string_view bytes,
              const qsim::fabric::QoSProfile & ) override
    {
        if ( bus->failPut ) throw std::runtime_error( "put" );
        CHECK( open_ );
        std::lock_guard<std::mutex> lock( bus->mutex );
        bus->key = key;
        bus->published = bytes;
    }
    std::unique_ptr<qsim::fabric::SubscriberHandle>
    declare_subscriber( std::string_view key, qsim::fabric::SampleCallback cb,
                        const qsim::fabric::QoSProfile & ) override
    {
        CHECK( key == "qsim/arm/joint_states" );
        std::lock_guard<std::mutex> lock( bus->mutex );
        bus->receive = std::move( cb );
        return std::make_unique<Handle>( bus );
    }
};
Json Config( bool rx )
{
    Json c = { { "name", "test" },
               { "id", 0 },
               { "direction", rx ? "rx" : "tx" },
               { "contract_type", rx ? "JointState" : "JointCommand" },
               { "robot_name", "arm" },
               { "joint_names", { "a", "b" } },
               { "buffer_slot", 3 } };
    if ( rx )
    {
        c["missing_measurements"] = "nan";
        c["output_buffer_ids"] = { 0 };
    }
    return Json{ { "static", c } };
}
struct StateBuffer
{
    JointState_t data[2];
    JointStateBufferDescriptor_t desc;
    StateBuffer()
    {
        desc.pBuf = reinterpret_cast<uint8_t *>( data );
        desc.size = sizeof( data );
    }
};
struct CommandBuffer
{
    JointCommand_t data[2];
    JointCommandBufferDescriptor_t desc;
    CommandBuffer()
    {
        desc.pBuf = reinterpret_cast<uint8_t *>( data );
        desc.size = sizeof( data );
        desc.validSize = sizeof( data );
        desc.jointCount = 2;
        desc.mode = JointCommandMode::POSITION;
        CHECK( data[0].name.Assign( "b" ) == QC_STATUS_OK );
        data[0].position = 0.0;
        CHECK( data[1].name.Assign( "a" ) == QC_STATUS_OK );
        data[1].position = 1.0;
    }
};
Wire::JointState State( double time = 1.0 )
{
    Wire::JointState s;
    s.set_tick_id( 7 );
    s.set_sim_time( time );
    auto *b = s.add_joints();
    b->set_name( "b" );
    b->set_position( 2.0f );
    auto *a = s.add_joints();
    a->set_name( "a" );
    a->set_position( 1.0f );
    return s;
}
template<class F>
void Wait( F f )
{
    const auto end = std::chrono::steady_clock::now() + 3s;
    while ( !f() && std::chrono::steady_clock::now() < end ) std::this_thread::sleep_for( 1ms );
    CHECK( f() );
}
QsimMonitor_t Monitor( QsimAdapter &node )
{
    QsimMonitor_t m{};
    uint32_t size = sizeof( m );
    CHECK( node.GetMonitoringIfs().Place( &m, size ) == QC_STATUS_OK );
    return m;
}
void ConverterTests()
{
    Qsim::Mapping m{ "arm", "base_link", { "a", "b" } };
    CommandBuffer command;
    Wire::JointCommand out;
    CHECK( Qsim::Encode( command.desc, m, 42, out ) );
    CHECK( out.targets( 0 ).name() == "a" && out.targets( 0 ).position() == 1.0f );
    CHECK( out.mode() == Wire::JointCommand::POSITION && out.seq() == 42 &&
           out.robot_name() == "arm" );
    const auto original = out.SerializeAsString();
    CHECK( original.find( '\0' ) != std::string::npos );
    command.data[0].position = std::numeric_limits<double>::infinity();
    CHECK( !Qsim::Encode( command.desc, m, 43, out ) && out.SerializeAsString() == original );
    command.data[0].position = std::numeric_limits<double>::max();
    CHECK( !Qsim::Encode( command.desc, m, 43, out ) );
    command.data[0].position = 0;
    command.data[0].name.Assign( "a" );
    CHECK( !Qsim::Encode( command.desc, m, 43, out ) );
    command.data[0].name.Assign( "unknown" );
    CHECK( !Qsim::Encode( command.desc, m, 43, out ) );
    command.data[0].name.Assign( "b" );
    command.desc.mode = JointCommandMode::UNSPECIFIED;
    CHECK( !Qsim::Encode( command.desc, m, 43, out ) );
    command.desc.mode = JointCommandMode::POSITION;
    command.desc.validSize--;
    CHECK( !Qsim::Encode( command.desc, m, 43, out ) );
    StateBuffer buffer;
    auto s = State();
    CHECK( Qsim::Decode( s, m, 100, buffer.desc ) );
    CHECK( buffer.data[0].position == 1.0 && buffer.data[1].position == 2.0 );
    CHECK( std::isnan( buffer.data[0].velocity ) && std::isnan( buffer.data[0].effort ) );
    CHECK( buffer.desc.timestampNs == 100 && buffer.desc.GetJointPtr( 1 ) == buffer.data + 1 );
    s.add_joints()->CopyFrom( s.joints( 0 ) );
    CHECK( !Qsim::Decode( s, m, 200, buffer.desc ) && buffer.desc.timestampNs == 100 );
    s = State();
    s.mutable_joints()->RemoveLast();
    CHECK( !Qsim::Decode( s, m, 200, buffer.desc ) );
    s = State();
    s.mutable_joints( 0 )->set_position( std::numeric_limits<float>::quiet_NaN() );
    CHECK( !Qsim::Decode( s, m, 200, buffer.desc ) );
    s = State();
    s.mutable_joints( 0 )->set_name( std::string( 64, 'x' ) );
    CHECK( !Qsim::Decode( s, m, 200, buffer.desc ) );
    buffer.desc.size--;
    CHECK( !Qsim::Decode( State(), m, 200, buffer.desc ) );
    uint64_t ns = 0;
    CHECK( Qsim::SimTimestamp( 1.25, 100, ns ) && ns == 1250000100 );
    CHECK( !Qsim::SimTimestamp( -1, 100, ns ) );
    CHECK( !Qsim::SimTimestamp( std::numeric_limits<double>::infinity(), 100, ns ) );
    CHECK( !Qsim::SimTimestamp( 1e30, 100, ns ) );
    CHECK( !Qsim::SimTimestamp( 1.0, UINT64_MAX, ns ) );
    CHECK( !Qsim::SimTimestamp( 0.0, 0, ns ) );
}
void TxTests()
{
    auto bus = std::make_shared<Bus>();
    QsimAdapter node( [bus] { return std::make_unique<FakeTransport>( bus ); } );
    QCNodeInit_t init;
    init.config = Config( false ).dump();
    CHECK( node.Initialize( init ) == QC_STATUS_OK );
    bus->failOpen = true;
    CHECK( node.Start() == QC_STATUS_FAIL );
    CHECK( node.GetState() == QC_OBJECT_STATE_READY );
    bus->failOpen = false;
    CHECK( node.Start() == QC_STATUS_OK );
    CHECK( node.Start() == QC_STATUS_BAD_STATE );
    CommandBuffer command;
    NodeFrameDescriptor frame( 4 );
    frame.SetBuffer( 3, command.desc );
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_OK );
    Wire::JointCommand wire;
    CHECK( wire.ParseFromString( bus->published ) );
    CHECK( wire.seq() == 1 && wire.targets( 0 ).name() == "a" &&
           bus->key == "qsim/arm/arm/joint_cmd" );
    bus->failPut = true;
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_FAIL );
    bus->failPut = false;
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_OK );
    CHECK( wire.ParseFromString( bus->published ) && wire.seq() == 3 );
    CHECK( node.Stop() == QC_STATUS_OK && node.Stop() == QC_STATUS_OK );
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_BAD_STATE );
    CHECK( node.Start() == QC_STATUS_OK );
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_OK );
    CHECK( wire.ParseFromString( bus->published ) && wire.seq() == 4 );
    CHECK( node.DeInitialize() == QC_STATUS_OK );
    CHECK( bus->opens == 2 && bus->closes == 2 );
    auto monitor = Monitor( node );
    CHECK( monitor.published == 3 && monitor.transportErrors == 2 );
}
void RxTests()
{
    auto bus = std::make_shared<Bus>();
    StateBuffer buffer;
    QsimAdapter node( [bus] { return std::make_unique<FakeTransport>( bus ); } );
    std::atomic<int> callbacks{ 0 };
    QCNodeInit_t init;
    init.config = Config( true ).dump();
    init.buffers = { buffer.desc };
    init.callback = [&]( const QCNodeEventInfo_t &e ) {
        CHECK( &e.frameDesc.GetBuffer( 3 ) == &buffer.desc );
        CHECK( node.Stop() == QC_STATUS_BAD_STATE );
        ++callbacks;
    };
    CHECK( node.Initialize( init ) == QC_STATUS_OK && node.Start() == QC_STATUS_OK );
    auto msg = State().SerializeAsString();
    bus->Send( msg );
    Wait( [&] { return callbacks == 1; } );
    CHECK( buffer.desc.timestampNs > 1000000000000000000ULL );
    CHECK( buffer.data[0].position == 1.0 && std::isnan( buffer.data[0].velocity ) );
    bus->Send( msg );
    Wait( [&] { return Monitor( node ).noBuffer == 1; } );
    NodeFrameDescriptor frame( 4 );
    frame.SetBuffer( 3, buffer.desc );
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_OK );
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_ALREADY );
    bus->Send( std::string( 1, '\xff' ) );
    Wait( [&] { return Monitor( node ).rejected == 1; } );
    bus->Send( std::string( 1024 * 1024 + 1, 'x' ) );
    Wait( [&] { return Monitor( node ).rejected == 2; } );
    bus->Send( msg );
    Wait( [&] { return callbacks == 2; } );
    qsim::fabric::SampleCallback late;
    {
        std::lock_guard<std::mutex> lock( bus->mutex );
        late = bus->receive;
    }
    CHECK( node.Stop() == QC_STATUS_OK );
    late( msg );
    CHECK( callbacks == 2 );
    CHECK( node.DeInitialize() ==
           QC_STATUS_BAD_STATE );   // held buffers are not silently reclaimed.
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_OK );
    CHECK( node.Start() == QC_STATUS_OK );
    bus->Send( msg );
    Wait( [&] { return callbacks == 3; } );
    CHECK( node.Stop() == QC_STATUS_OK );
    CHECK( node.ProcessFrameDescriptor( frame ) == QC_STATUS_OK &&
           node.DeInitialize() == QC_STATUS_OK );
    late( msg );
    CHECK( callbacks == 3 );
}
void ConfigAndEpochTests()
{
    QsimAdapter node;
    std::string errors;
    auto c = Config( true );
    for ( const char *key : { "missing_measurements", "output_buffer_ids", "joint_names" } )
    {
        auto bad = c;
        bad["static"].erase( key );
        CHECK( node.GetConfigurationIfs().VerifyAndSet( bad.dump(), errors ) ==
               QC_STATUS_BAD_ARGUMENTS );
    }
    for ( const auto &pair :
          std::vector<std::pair<std::string, Json>>{ { "buffer_slot", -1 },
                                                     { "buffer_slot", 64 },
                                                     { "id", 256 },
                                                     { "queue_depth", 0 },
                                                     { "queue_depth", 1.5 },
                                                     { "direction", "tx" },
                                                     { "joint_names", { "a", "a" } },
                                                     { "zenoh_key", "qsim/other/joint_states" },
                                                     { "zenoh_key", "qsim/arm/*" },
                                                     { "missing_measurements", "zero" },
                                                     { "unknown", true } } )
    {
        auto bad = c;
        bad["static"][pair.first] = pair.second;
        CHECK( node.GetConfigurationIfs().VerifyAndSet( bad.dump(), errors ) ==
               QC_STATUS_BAD_ARGUMENTS );
    }
    auto bus = std::make_shared<Bus>();
    StateBuffer buffer;
    QsimAdapter rx( [bus] { return std::make_unique<FakeTransport>( bus ); } );
    c["static"]["timestamp_policy"] = "sim_epoch";
    c["static"]["sim_epoch_ns"] = 1000000000000000000ULL;
    QCNodeInit_t init;
    init.config = c.dump();
    init.buffers = { buffer.desc };
    std::atomic<int> n{ 0 };
    std::atomic<uint64_t> stamp{ 0 };
    init.callback = [&]( const QCNodeEventInfo_t &e ) {
        stamp = buffer.desc.timestampNs;
        CHECK( rx.ProcessFrameDescriptor( e.frameDesc ) == QC_STATUS_OK );
        ++n;
    };
    CHECK( rx.Initialize( init ) == QC_STATUS_OK && rx.Start() == QC_STATUS_OK );
    bus->Send( State( 2 ).SerializeAsString() );
    Wait( [&] { return n == 1; } );
    CHECK( stamp == 1000000002000000000ULL );
    bus->Send( State( 1 ).SerializeAsString() );
    Wait( [&] { return Monitor( rx ).rejected == 1; } );
    CHECK( n == 1 );
    CHECK( rx.Stop() == QC_STATUS_OK && rx.Start() == QC_STATUS_OK );
    bus->Send( State( 1 ).SerializeAsString() );
    Wait( [&] { return n == 2; } );
    CHECK( rx.DeInitialize() == QC_STATUS_OK );
}
void QueueAndStopTests()
{
    auto bus = std::make_shared<Bus>();
    StateBuffer buffer;
    QsimAdapter node( [bus] { return std::make_unique<FakeTransport>( bus ); } );
    auto c = Config( true );
    c["static"]["queue_depth"] = 2;
    QCNodeInit_t init;
    init.config = c.dump();
    init.buffers = { buffer.desc };
    std::atomic<bool> entered{ false }, release{ false }, stopped{ false };
    init.callback = [&]( const QCNodeEventInfo_t &e ) {
        entered = true;
        Wait( [&] { return release.load(); } );
        CHECK( node.ProcessFrameDescriptor( e.frameDesc ) == QC_STATUS_OK );
    };
    CHECK( node.Initialize( init ) == QC_STATUS_OK && node.Start() == QC_STATUS_OK );
    auto bytes = State().SerializeAsString();
    bus->Send( bytes );
    Wait( [&] { return entered.load(); } );
    for ( int i = 0; i < 10; ++i ) bus->Send( bytes );
    CHECK( Monitor( node ).dropped == 8 );
    std::thread stopper( [&] {
        CHECK( node.Stop() == QC_STATUS_OK );
        stopped = true;
    } );
    Wait( [&] { return node.GetState() == QC_OBJECT_STATE_STOPING; } );
    CHECK( !stopped );
    release = true;
    stopper.join();
    CHECK( stopped );
    CHECK( node.DeInitialize() == QC_STATUS_OK );
}
int main()
{
    ConverterTests();
    TxTests();
    RxTests();
    ConfigAndEpochTests();
    QueueAndStopTests();
    std::cout << "Converters, config, transport failures, RX/TX, restart, buffer ownership, queue "
                 "and concurrent stop: PASS\n";
}
