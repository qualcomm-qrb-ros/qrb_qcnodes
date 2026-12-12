// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "QC/Node/QsimAdapter.hpp"
#include "QC/Node/NodeBase.hpp"
#include "QsimConverter.hpp"
#include "qsim/fabric/session.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <nlohmann/json.hpp>
#include <thread>
#include <unordered_set>

namespace QC
{
namespace Node
{
namespace
{
using Json = nlohmann::json;
using namespace Qsim;
thread_local const void *callbackOwner = nullptr;
constexpr size_t MaxPayload = 1024 * 1024;
uint64_t RealtimeNs()
{
    return static_cast<uint64_t>( std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::system_clock::now().time_since_epoch() )
                                          .count() );
}
template<class F>
QCStatus_e Status( F &&fn ) noexcept
{
    try
    {
        return fn();
    }
    catch ( const std::bad_alloc & )
    {
        return QC_STATUS_NOMEM;
    }
    catch ( ... )
    {
        return QC_STATUS_FAIL;
    }
}
struct Settings : QCNodeConfigBase_t
{
    Mapping mapping;
    bool rx = true;
    std::string key;
    uint32_t slot = 0;
    size_t depth = 16;
    uint64_t epoch = 0;   // 0 = host reception time, otherwise explicit simulation epoch.
    std::vector<uint32_t> bufferIds;
    qsim::fabric::FabricConfig fabric;
};
uint64_t Unsigned( const Json &j, const char *key, uint64_t fallback, uint64_t max )
{
    if ( !j.contains( key ) ) return fallback;
    const auto &v = j.at( key );
    if ( !v.is_number_unsigned() && !( v.is_number_integer() && v.get<int64_t>() >= 0 ) )
        throw std::invalid_argument( std::string( key ) + " must be a nonnegative integer" );
    const auto n = v.get<uint64_t>();
    if ( n > max ) throw std::invalid_argument( std::string( key ) + " is out of range" );
    return n;
}
Settings Parse( const std::string &text )
{
    const auto root = Json::parse( text );
    if ( root.size() != 1 || !root.contains( "static" ) || !root.at( "static" ).is_object() )
        throw std::invalid_argument( "only a static configuration is supported" );
    const auto &j = root.at( "static" );
    const std::unordered_set<std::string> keys = { "name",
                                                   "id",
                                                   "contract_type",
                                                   "direction",
                                                   "robot_name",
                                                   "joint_names",
                                                   "frame_id",
                                                   "zenoh_key",
                                                   "buffer_slot",
                                                   "output_buffer_ids",
                                                   "queue_depth",
                                                   "missing_measurements",
                                                   "timestamp_policy",
                                                   "sim_epoch_ns",
                                                   "fabric" };
    for ( auto it = j.begin(); it != j.end(); ++it )
        if ( !keys.count( it.key() ) ) throw std::invalid_argument( "unknown option: " + it.key() );
    Settings c;
    c.nodeId.name = j.at( "name" ).get<std::string>();
    if ( c.nodeId.name.empty() || c.nodeId.name.size() > 63 || !j.contains( "id" ) )
        throw std::invalid_argument( "name and id are required" );
    c.nodeId.id = static_cast<uint8_t>( Unsigned( j, "id", 0, 255 ) );
    c.nodeId.type = QC_NODE_TYPE_QSIM_ADAPTER;
    const auto dir = j.at( "direction" ).get<std::string>();
    const auto type = j.at( "contract_type" ).get<std::string>();
    if ( !( ( dir == "rx" && type == "JointState" ) || ( dir == "tx" && type == "JointCommand" ) ) )
        throw std::invalid_argument( "supported mappings: JointState/rx, JointCommand/tx" );
    c.rx = dir == "rx";
    c.mapping.robot = j.at( "robot_name" ).get<std::string>();
    c.mapping.frameId = j.value( "frame_id", std::string( "base_link" ) );
    c.mapping.joints = j.at( "joint_names" ).get<std::vector<std::string>>();
    if ( !ValidMapping( c.mapping ) ||
         c.mapping.robot.find_first_of( "/$*?# \t\n\r" ) != std::string::npos )
        throw std::invalid_argument( "invalid robot, frame or joint names" );
    c.key = j.value( "zenoh_key",
                     "qsim/" + c.mapping.robot + ( c.rx ? "/joint_states" : "/arm/joint_cmd" ) );
    const std::string prefix = "qsim/" + c.mapping.robot + "/";
    if ( c.key.size() > 512 || c.key.compare( 0, prefix.size(), prefix ) != 0 ||
         c.key.find_first_of( "$*?# \t\n\r" ) != std::string::npos ||
         c.key.find( '\0' ) != std::string::npos || c.key.find( "//" ) != std::string::npos ||
         c.key.back() == '/' )
        throw std::invalid_argument( "zenoh_key must be a concrete key under qsim/{robot}/" );
    c.slot = static_cast<uint32_t>( Unsigned( j, "buffer_slot", 0, 63 ) );
    c.depth = static_cast<size_t>( Unsigned( j, "queue_depth", 16, 256 ) );
    if ( !c.depth ) throw std::invalid_argument( "queue_depth must be positive" );
    if ( c.rx )
    {
        if ( j.value( "missing_measurements", std::string() ) != "nan" )
            throw std::invalid_argument(
                    "RX requires explicit missing_measurements=nan consumer agreement" );
        const auto policy = j.value( "timestamp_policy", std::string( "receive_realtime" ) );
        if ( policy == "sim_epoch" )
        {
            c.epoch = Unsigned( j, "sim_epoch_ns", 0, std::numeric_limits<uint64_t>::max() );
            if ( !c.epoch )
                throw std::invalid_argument( "sim_epoch requires a nonzero sim_epoch_ns" );
        }
        else if ( policy != "receive_realtime" || j.contains( "sim_epoch_ns" ) )
            throw std::invalid_argument( "invalid timestamp policy/epoch combination" );
        const auto &ids = j.at( "output_buffer_ids" );
        if ( !ids.is_array() || ids.empty() || ids.size() > 32 )
            throw std::invalid_argument( "RX requires 1..32 output buffer IDs" );
        std::unordered_set<uint32_t> seen;
        for ( const auto &id : ids )
        {
            Json entry = { { "id", id } };
            auto n = static_cast<uint32_t>( Unsigned( entry, "id", 0, UINT32_MAX ) );
            if ( !seen.insert( n ).second )
                throw std::invalid_argument( "duplicate output buffer ID" );
            c.bufferIds.push_back( n );
        }
    }
    else if ( j.contains( "output_buffer_ids" ) || j.contains( "missing_measurements" ) ||
              j.contains( "timestamp_policy" ) || j.contains( "sim_epoch_ns" ) )
        throw std::invalid_argument( "RX-only option on TX node" );
    // Explicit config, independent of environment variables.
    if ( j.contains( "fabric" ) )
    {
        const auto &f = j.at( "fabric" );
        if ( !f.is_object() ) throw std::invalid_argument( "fabric must be an object" );
        for ( auto it = f.begin(); it != f.end(); ++it )
            if ( it.key() != "mode" && it.key() != "connect" && it.key() != "listen" &&
                 it.key() != "multicast" )
                throw std::invalid_argument( "unknown fabric option" );
        const auto mode = f.value( "mode", std::string( "peer" ) );
        if ( mode == "peer" ) c.fabric.mode = qsim::fabric::FabricMode::PEER;
        else if ( mode == "client" )
            c.fabric.mode = qsim::fabric::FabricMode::CLIENT;
        else
            throw std::invalid_argument( "fabric mode must be peer or client" );
        c.fabric.connect = f.value( "connect", std::vector<std::string>{} );
        c.fabric.listen = f.value( "listen", std::vector<std::string>{} );
        c.fabric.multicast = f.value( "multicast", true );
        for ( const auto &list : { c.fabric.connect, c.fabric.listen } )
            for ( const auto &ep : list )
                if ( ep.empty() || ep.size() > 256 ||
                     ep.find_first_of( "\"\\\n\r\t" ) != std::string::npos ||
                     ep.find( '\0' ) != std::string::npos )
                    throw std::invalid_argument( "invalid Fabric endpoint" );
        if ( mode == "client" && c.fabric.connect.empty() )
            throw std::invalid_argument( "client requires connect endpoints" );
    }
    return c;
}
struct Counts
{
    std::atomic<uint64_t> received{ 0 }, delivered{ 0 }, published{ 0 }, rejected{ 0 },
            dropped{ 0 }, noBuffer{ 0 }, transportErrors{ 0 }, callbackErrors{ 0 };
    QsimMonitor_t Snapshot() const
    {
        QsimMonitor_t r{};
        r.numOfEntries = 8;
        r.received = received;
        r.delivered = delivered;
        r.published = published;
        r.rejected = rejected;
        r.dropped = dropped;
        r.noBuffer = noBuffer;
        r.transportErrors = transportErrors;
        r.callbackErrors = callbackErrors;
        return r;
    }
};
struct Inbox
{
    struct Packet
    {
        std::string bytes;
        uint64_t receivedNs;
    };
    std::mutex mutex;
    std::condition_variable cv;
    bool active = true;
    size_t depth = 16;
    std::deque<Packet> packets;
    std::shared_ptr<Counts> counts;
};
}   // namespace

class QsimAdapter::Impl
{
public:
    explicit Impl( TransportFactory f )
        : factory( std::move( f ) ),
          configView( *this ),
          monitorView( *this )
    {}
    struct ConfigView : QCNodeConfigIfs
    {
        Impl &p;
        explicit ConfigView( Impl &owner ) : p( owner ) {}
        QCStatus_e VerifyAndSet( const std::string text, std::string &errors ) override
        {
            std::lock_guard<std::mutex> lock( p.io );
            if ( p.state != QC_OBJECT_STATE_INITIAL ) return QC_STATUS_BAD_STATE;
            try
            {
                auto c = Parse( text );
                p.config = std::move( c );
                errors.clear();
                return QC_STATUS_OK;
            }
            catch ( const std::exception &e )
            {
                errors = e.what();
                return QC_STATUS_BAD_ARGUMENTS;
            }
        }
        QCStatus_e GetOptions( std::string &out ) override
        {
            out = R"({"version":1,"mappings":[{"contract_type":"JointState","direction":"rx"},{"contract_type":"JointCommand","direction":"tx"}],"configuration":"docs/qsim_adapter.md","buffer_slot":{"minimum":0,"maximum":63},"queue_depth":{"minimum":1,"maximum":256},"missing_measurements":["nan"],"timestamp_policy":["receive_realtime","sim_epoch"]})";
            return QC_STATUS_OK;
        }
        const QCNodeConfigBase_t &Get() override { return p.config; }
    };
    struct MonitorView : QCNodeMonitoringIfs
    {
        Impl &p;
        explicit MonitorView( Impl &owner ) : p( owner ) {}
        QCStatus_e VerifyAndSet( const std::string, std::string & ) override
        {
            return QC_STATUS_UNSUPPORTED;
        }
        QCStatus_e GetOptions( std::string &out ) override
        {
            out = R"({"counters":["received","delivered","published","rejected","dropped","noBuffer","transportErrors","callbackErrors"],"published":"local publish success, not execution ACK"})";
            return QC_STATUS_OK;
        }
        const QCNodeMonitoringBase_t &Get() override
        {
            thread_local QsimMonitor_t snapshot;
            snapshot = p.counts->Snapshot();
            return snapshot;
        }
        uint32_t GetMaximalSize() override { return sizeof( QsimMonitor_t ); }
        uint32_t GetCurrentSize() override { return sizeof( QsimMonitor_t ); }
        QCStatus_e Place( void *ptr, uint32_t &size ) override
        {
            if ( !ptr ) return QC_STATUS_BAD_ARGUMENTS;
            if ( size < sizeof( QsimMonitor_t ) )
            {
                size = sizeof( QsimMonitor_t );
                return QC_STATUS_OUT_OF_BOUND;
            }
            const auto data = p.counts->Snapshot();
            std::memcpy( ptr, &data, sizeof( data ) );
            size = sizeof( data );
            return QC_STATUS_OK;
        }
    };
    TransportFactory factory;
    Settings config;
    ConfigView configView;
    MonitorView monitorView;
    std::shared_ptr<Counts> counts = std::make_shared<Counts>();
    std::atomic<QCObjectState_e> state{ QC_OBJECT_STATE_INITIAL };
    std::mutex lifecycle, io;
    QCNodeEventCallBack_t callback;
    std::vector<QRB::Memory::JointStateBufferDescriptor_t *> buffers;
    std::vector<bool> held;
    std::shared_ptr<Inbox> inbox;
    std::unique_ptr<qsim::fabric::Transport> transport;
    std::unique_ptr<qsim::fabric::FabricSession> session;
    std::unique_ptr<qsim::fabric::SubscriberHandle> subscription;
    std::unique_ptr<qsim::fabric::Channel<Qsim::Wire::JointCommand>> command;
    std::thread worker;
    std::unique_ptr<NodeFrameDescriptor> frame;
    uint64_t sequence = 0;
    double lastSimTime = -1;

    void Close() noexcept
    {
        // Caller has serialized lifecycle and joined delivery. Late transport
        // callbacks only retain Inbox, never this node or its buffers.
        try
        {
            if ( subscription ) subscription->undeclare();
        }
        catch ( ... )
        {
            ++counts->transportErrors;
        }
        subscription.reset();
        command.reset();
        if ( session ) session->close();
        session.reset();
        transport.reset();
        inbox.reset();
    }
    void DisableInbox()
    {
        if ( inbox )
        {
            std::lock_guard<std::mutex> lock( inbox->mutex );
            inbox->active = false;
            inbox->packets.clear();
            inbox->cv.notify_all();
        }
    }
    void StopLocked()
    {
        {
            std::lock_guard<std::mutex> lock( io );
            state = QC_OBJECT_STATE_STOPING;
            DisableInbox();
        }
        if ( worker.joinable() ) worker.join();
        std::lock_guard<std::mutex> lock( io );
        Close();
        state = QC_OBJECT_STATE_READY;
    }
    void Deliver() noexcept
    {
        callbackOwner = this;
        for ( ;; )
        {
            Inbox::Packet packet;
            {
                std::unique_lock<std::mutex> lock( inbox->mutex );
                inbox->cv.wait( lock, [&] { return !inbox->active || !inbox->packets.empty(); } );
                if ( !inbox->active ) break;
                packet = std::move( inbox->packets.front() );
                inbox->packets.pop_front();
            }
            try
            {
                Qsim::Wire::JointState message;
                if ( !message.ParseFromString( packet.bytes ) )
                {
                    ++counts->rejected;
                    continue;
                }
                QRB::Memory::JointStateBufferDescriptor_t *output = nullptr;
                {
                    std::lock_guard<std::mutex> lock( io );
                    if ( state != QC_OBJECT_STATE_RUNNING ) continue;
                    size_t index = 0;
                    while ( index < held.size() && held[index] ) ++index;
                    if ( index == held.size() )
                    {
                        ++counts->noBuffer;
                        continue;
                    }
                    uint64_t stamp = packet.receivedNs;
                    if ( config.epoch &&
                         ( message.sim_time() < lastSimTime ||
                           !Qsim::SimTimestamp( message.sim_time(), config.epoch, stamp ) ) )
                    {
                        ++counts->rejected;
                        continue;
                    }
                    if ( !Qsim::Decode( message, config.mapping, stamp, *buffers[index] ) )
                    {
                        ++counts->rejected;
                        continue;
                    }
                    lastSimTime = message.sim_time();
                    output = buffers[index];
                    held[index] = true;
                }
                (void) frame->SetBuffer( config.slot, *output );
                QCNodeEventInfo_t event( *frame, config.nodeId, QC_STATUS_OK,
                                         QC_OBJECT_STATE_RUNNING );
                ++counts->delivered;
                try
                {
                    callback( event );
                }
                catch ( ... )
                {
                    ++counts->callbackErrors;
                }
            }
            catch ( ... )
            {
                ++counts->rejected;
            }
        }
        callbackOwner = nullptr;
    }
};

QsimAdapter::QsimAdapter( TransportFactory f ) : m_impl( std::make_unique<Impl>( std::move( f ) ) )
{}
QsimAdapter::~QsimAdapter()
{
    // Deleting a node from its own callback is forbidden, as with other QCNodes.
    if ( m_impl->state == QC_OBJECT_STATE_RUNNING ) (void) Stop();
    m_impl->Close();
}
QCStatus_e QsimAdapter::Initialize( QCNodeInit_t &init )
{
    auto &p = *m_impl;
    if ( callbackOwner == &p ) return QC_STATUS_BAD_STATE;
    std::lock_guard<std::mutex> life( p.lifecycle );
    std::lock_guard<std::mutex> lock( p.io );
    if ( p.state != QC_OBJECT_STATE_INITIAL ) return QC_STATUS_BAD_STATE;
    return Status( [&] {
        Settings config;
        try
        {
            config = Parse( init.config );
        }
        catch ( ... )
        {
            return QC_STATUS_BAD_ARGUMENTS;
        }
        std::vector<QRB::Memory::JointStateBufferDescriptor_t *> buffers;
        if ( config.rx )
        {
            if ( !init.callback ) return QC_STATUS_BAD_ARGUMENTS;
            std::unordered_set<const void *> descriptors;
            std::vector<std::pair<uintptr_t, uintptr_t>> ranges;
            for ( auto id : config.bufferIds )
            {
                if ( id >= init.buffers.size() ) return QC_STATUS_INVALID_BUF;
                auto *b = dynamic_cast<QRB::Memory::JointStateBufferDescriptor_t *>(
                        &init.buffers[id].get() );
                if ( !b || !Qsim::StateBufferFits( *b, config.mapping.joints.size() ) ||
                     !descriptors.insert( b ).second )
                    return QC_STATUS_INVALID_BUF;
                const auto begin = reinterpret_cast<uintptr_t>( b->GetDataPtr() );
                const size_t bytes =
                        config.mapping.joints.size() * sizeof( QRB::Memory::JointState_t );
                if ( begin > UINTPTR_MAX - bytes ) return QC_STATUS_INVALID_BUF;
                for ( const auto &range : ranges )
                    if ( begin < range.second && range.first < begin + bytes )
                        return QC_STATUS_INVALID_BUF;
                ranges.emplace_back( begin, begin + bytes );
                buffers.push_back( b );
            }
        }
        std::vector<bool> held( buffers.size(), false );
        auto callback = init.callback;
        auto frame = std::make_unique<NodeFrameDescriptor>( config.slot + 1 );
        p.config = std::move( config );
        p.buffers = std::move( buffers );
        p.held = std::move( held );
        p.frame = std::move( frame );
        p.callback = std::move( callback );
        p.state = QC_OBJECT_STATE_READY;
        return QC_STATUS_OK;
    } );
}
QCStatus_e QsimAdapter::Start()
{
    auto &p = *m_impl;
    if ( callbackOwner == &p ) return QC_STATUS_BAD_STATE;
    std::lock_guard<std::mutex> life( p.lifecycle );
    std::lock_guard<std::mutex> lock( p.io );
    if ( p.state != QC_OBJECT_STATE_READY ) return QC_STATUS_BAD_STATE;
    const auto result = Status( [&] {
        if ( p.factory ) p.transport = p.factory();
#ifndef QRB_QSIM_TEST_TRANSPORT_ONLY
        else
            p.transport = std::make_unique<qsim::fabric::ZenohTransport>();
#endif
        if ( !p.transport ) return QC_STATUS_NO_RESOURCE;
        p.session = std::make_unique<qsim::fabric::FabricSession>( *p.transport, p.config.fabric );
        p.session->open();
        if ( p.config.rx )
        {
            p.inbox = std::make_shared<Inbox>();
            p.inbox->depth = p.config.depth;
            p.inbox->counts = p.counts;
            const auto inbox = p.inbox;
            // Raw Fabric subscription bounds payload allocation and counts parse
            // errors; typed Channel currently swallows malformed protobufs.
            p.subscription = p.transport->declare_subscriber(
                    p.config.key,
                    [inbox]( std::string_view bytes ) noexcept {
                        try
                        {
                            std::lock_guard<std::mutex> lock( inbox->mutex );
                            if ( !inbox->active ) return;
                            ++inbox->counts->received;
                            if ( bytes.size() > MaxPayload )
                            {
                                ++inbox->counts->rejected;
                                return;
                            }
                            if ( inbox->packets.size() >= inbox->depth )
                            {
                                inbox->packets.pop_front();
                                ++inbox->counts->dropped;
                            }
                            inbox->packets.push_back( { std::string( bytes ), RealtimeNs() } );
                            inbox->cv.notify_one();
                        }
                        catch ( ... )
                        {
                            ++inbox->counts->rejected;
                        }
                    },
                    qsim::fabric::profile_for( qsim::fabric::QoS::LATEST ) );
            if ( !p.subscription ) throw std::runtime_error( "Fabric returned no subscription" );
        }
        else
            p.command = std::make_unique<qsim::fabric::Channel<Qsim::Wire::JointCommand>>(
                    p.session->channel<Qsim::Wire::JointCommand>( p.config.key,
                                                                  qsim::fabric::QoS::EVENT ) );
        p.lastSimTime = -1;
        p.state = QC_OBJECT_STATE_RUNNING;
        if ( p.config.rx ) p.worker = std::thread( [&p] { p.Deliver(); } );
        return QC_STATUS_OK;
    } );
    if ( result != QC_STATUS_OK )
    {
        ++p.counts->transportErrors;
        p.DisableInbox();
        p.Close();
        p.state = QC_OBJECT_STATE_READY;
    }
    return result;
}
QCStatus_e QsimAdapter::Stop()
{
    auto &p = *m_impl;
    if ( callbackOwner == &p ) return QC_STATUS_BAD_STATE;
    std::lock_guard<std::mutex> life( p.lifecycle );
    if ( p.state == QC_OBJECT_STATE_READY ) return QC_STATUS_OK;
    if ( p.state != QC_OBJECT_STATE_RUNNING ) return QC_STATUS_BAD_STATE;
    p.StopLocked();
    return QC_STATUS_OK;
}
QCStatus_e QsimAdapter::DeInitialize()
{
    auto &p = *m_impl;
    if ( callbackOwner == &p ) return QC_STATUS_BAD_STATE;
    std::lock_guard<std::mutex> life( p.lifecycle );
    if ( p.state == QC_OBJECT_STATE_RUNNING ) p.StopLocked();
    std::lock_guard<std::mutex> lock( p.io );
    for ( bool held : p.held )
        if ( held ) return QC_STATUS_BAD_STATE;
    p.buffers.clear();
    p.held.clear();
    p.frame.reset();
    p.callback = {};
    p.state = QC_OBJECT_STATE_INITIAL;
    return QC_STATUS_OK;
}
QCStatus_e QsimAdapter::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frame )
{
    auto &p = *m_impl;
    std::lock_guard<std::mutex> lock( p.io );
    return Status( [&] {
        if ( p.state == QC_OBJECT_STATE_INITIAL ) return QC_STATUS_BAD_STATE;
        auto *buffer = &frame.GetBuffer( p.config.slot );
        if ( p.config.rx )
        {
            for ( size_t i = 0; i < p.buffers.size(); ++i )
                if ( buffer == p.buffers[i] )
                {
                    if ( !p.held[i] ) return QC_STATUS_ALREADY;
                    p.held[i] = false;
                    return QC_STATUS_OK;
                }
            return QC_STATUS_INVALID_BUF;
        }
        if ( p.state != QC_OBJECT_STATE_RUNNING ) return QC_STATUS_BAD_STATE;
        auto *input = dynamic_cast<QRB::Memory::JointCommandBufferDescriptor_t *>( buffer );
        Qsim::Wire::JointCommand message;
        if ( !input || p.sequence == UINT64_MAX ||
             !Qsim::Encode( *input, p.config.mapping, p.sequence + 1, message ) )
        {
            ++p.counts->rejected;
            return QC_STATUS_INVALID_BUF;
        }
        ++p.sequence;   // A failed publish also consumes its sequence; never claim exactly-once.
        try
        {
            p.command->publish( message );
        }
        catch ( ... )
        {
            ++p.counts->transportErrors;
            return QC_STATUS_FAIL;
        }
        ++p.counts->published;
        return QC_STATUS_OK;
    } );
}
QCObjectState_e QsimAdapter::GetState()
{
    return m_impl->state;
}
QCNodeConfigIfs &QsimAdapter::GetConfigurationIfs()
{
    return m_impl->configView;
}
QCNodeMonitoringIfs &QsimAdapter::GetMonitoringIfs()
{
    return m_impl->monitorView;
}

#ifndef QRB_QSIM_TEST_TRANSPORT_ONLY
const NodeRegistrar<QsimAdapter> g_registerQsimAdapter{ QC_NODE_TYPE_QSIM_ADAPTER };
#endif
}   // namespace Node
}   // namespace QC
