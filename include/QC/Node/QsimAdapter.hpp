// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#ifndef QRB_QSIM_ADAPTER_HPP
#define QRB_QSIM_ADAPTER_HPP

#include "QC/Node/Ifs/QCNodeIfs.hpp"
#include <functional>
#include <memory>

namespace qsim
{
namespace fabric
{
class Transport;
}
}   // namespace qsim
namespace QC
{
namespace Node
{

// CUSTOM_0..6 are already used by QRB/ROS nodes. Requires the SDK's
// extended QCNodeType_e; do not register another node on CUSTOM_7.
#define QC_NODE_TYPE_QSIM_ADAPTER QC_NODE_TYPE_CUSTOM_7

struct QsimMonitor_t : QCNodeMonitoringBase_t
{
    uint64_t received = 0;
    uint64_t delivered = 0;
    uint64_t published = 0;
    uint64_t rejected = 0;
    uint64_t dropped = 0;
    uint64_t noBuffer = 0;
    uint64_t transportErrors = 0;
    uint64_t callbackErrors = 0;
};

/** Position-command TX or joint-state RX, one Flow per instance.
 * See docs/qsim_adapter.md for configuration, clock and missing-value semantics.
 * RX callback frames are temporary, but their buffers remain application-owned
 * until returned through ProcessFrameDescriptor (also allowed while stopped).
 * Start/Stop/Initialize/DeInitialize cannot be called from the event callback.
 * Stop joins delivery and prevents any further callbacks. Destruction and
 * DeInitialize require the application to return all held output buffers.
 */
class QsimAdapter final : public QCNodeIfs
{
public:
    // Injection is optional, for tests or an application-owned Fabric backend.
    // A fresh transport is created at every Start, including after failures.
    using TransportFactory = std::function<std::unique_ptr<qsim::fabric::Transport>()>;
    explicit QsimAdapter( TransportFactory factory = {} );
    ~QsimAdapter() override;
    QsimAdapter( const QsimAdapter & ) = delete;
    QsimAdapter &operator=( const QsimAdapter & ) = delete;

    QCStatus_e Initialize( QCNodeInit_t &config ) override;
    QCStatus_e DeInitialize() override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frame ) override;
    QCObjectState_e GetState() override;
    QCNodeConfigIfs &GetConfigurationIfs() override;
    QCNodeMonitoringIfs &GetMonitoringIfs() override;

private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};
}   // namespace Node
}   // namespace QC
#endif
