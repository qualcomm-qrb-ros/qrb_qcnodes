# QSIM joint adapter (FR206912, IQ10.LE.2.0)

The adapter converts graph-level QRB Descriptors directly to/from QSIM's native
`datacontract.qsim.v1` messages. It uses QSIM C++ Fabric, not ROS or a canonical
manipulation bridge. One instance is either `JointCommand/tx` or `JointState/rx`;
use two nodes for bidirectional communication.

## Dependencies and build

Requires qrb_contracts with `Control/JointCommandBufferDescriptor.hpp`, QCNode 2.0,
QSim C++ Fabric and its generated protobufs, nlohmann-json, CMake 3.20+, and C++17 threads.
Existing builds remain unchanged unless `QRB_ENABLE_QSIM=ON`.

Source baselines used for development:

* qrb_qcnodes: `63a26530c1ffae2168ac8f36b39ccc60b1895c52` plus this change.
* qrb_contracts: `aaec5c23a73db4811a08fb1d981d243dfc97fe0f` plus the companion JointCommand change.
* QSIM (`qcc-iot/qc-robotics`, `production/simulation`): `2444db1418aaeda631e2eb64f770e77890238395`.
* QCNode: `ba448d9c92401f6b514bc51665b461b47cfbc366` (`qcnode.auto.2.0`), plus the SDK's
  `0001-fix-extend-node-and-buffer-ID.patch` from meta-qcom-robotics-sdk PR #451.
  This is the same custom-type extension required by Lidar/RobotBase. QSIM takes
  `QC_NODE_TYPE_CUSTOM_7`; check that this slot is unique in the final image.

**Binary payload prerequisite:** the baseline Fabric calls
`zenoh::Bytes(std::string(payload))`. With zenoh-cpp 1.0.0 this selects the rvalue
string constructor and can truncate at NUL. Apply upstream qc-robotics #138 or the
equivalent [one-line patch](../dependencies/qsim-binary-payload.patch) before building
the SDK. The patch is relative to `production/simulation`. Do not apply both. The
adapter does not copy or replace Fabric's implementation. Test the exact deployed
SDK with embedded-NUL protobufs; a fake Transport cannot establish binary safety.

Install the fixed QSim SDK, qrb_contracts and JSON dependency using your toolchain.
When this repository is added to QCNode's build, enable:

```sh
cmake ... -DQRB_ENABLE_QSIM=ON -DQRB_QSIM_BUILD_SAMPLE=ON \
  -DQSim_DIR=/prefix/lib/cmake/QSim
```

If the SDK uses a hook adding individual node directories instead of this repository's
root, add `source/Node/qsim` in that hook and set `QRB_QCNODES_ROOT`. The target
`QCNodeQsimAdapter` is an OBJECT library and is linked into the parent's `QCNode`
target at the end of configure, preserving its static factory registration.
Direct applications may link `QCNodeQsimAdapter` as the sample does. All dependencies
must already be installed: the adapter never downloads during configure/build.

## Configuration

See runnable [RX](../tests/sample/qsim/rx.json) and [TX](../tests/sample/qsim/tx.json)
configurations. `arm`, `a` and `b` are test identities; replace them with the actual
robot and joint names from the QSIM scene before attempting a physical simulation.

| Static option | Meaning |
| --- | --- |
| `name`, `id` | Required node name (1..63 bytes) and ID (0..255) |
| `contract_type`, `direction` | Exactly `JointState`/`rx` or `JointCommand`/`tx` |
| `robot_name`, `joint_names` | Required robot and ordered set of 1..256 unique joints; names up to 63 bytes |
| `frame_id` | Output reference frame, default `base_link` |
| `zenoh_key` | Default `qsim/{robot}/joint_states` or `qsim/{robot}/arm/joint_cmd`; optional concrete override under the same robot prefix; wildcards rejected |
| `buffer_slot` | Frame slot, default 0, maximum 63 |
| `output_buffer_ids` | RX only: 1..32 indices in `QCNodeInit_t::buffers`; distinct buffers with nonoverlapping writable payloads |
| `queue_depth` | RX bounded queue, default 16, range 1..256; oldest queued message dropped on overflow |
| `missing_measurements` | RX requires explicit `nan`: consumer agrees that velocity and effort are unavailable, not zero |
| `timestamp_policy` | RX: `receive_realtime` (default) or explicit `sim_epoch` |
| `sim_epoch_ns` | Required positive epoch only for `sim_epoch` |
| `fabric` | `mode` peer/client, `connect` and `listen` endpoint arrays, `multicast` boolean; client requires connect endpoints |

Only static configuration is accepted. Unknown fields, wrong types, unsupported
mapping pairs and changes while initialized are rejected. Default Fabric is peer
with multicast enabled, with no environment-variable overrides. LATEST is requested
for RX and EVENT for TX; actual transport QoS support depends on the fixed Fabric
version (the baseline Zenoh transport treats these profiles as advisory).

## Data semantics

TX requires exactly the configured joint set, with finite positions. It reorders by
name, checks double-to-float overflow and explicitly maps POSITION (QRB enum 1 to
QSIM enum 0). Float precision loss is expected. A monotonically increasing `seq`
is consumed on every publish attempt and retained across Stop/Start on the same
object. `tick_id` is 0: no simulator tick is inferred from a wall-clock timestamp.
The graph command's creation stamp/frame are not represented on the QSIM wire.
Publish success means local submission, not execution or ACK. There is no command
expiry, limit controller, interpolation, or guaranteed exactly-once delivery.

RX accepts a superset of configured joints but rejects any duplicate name, missing
required joint, non-finite position, negative/non-finite simulation time or oversized
message. It promotes float positions to double, reorders by name, and writes NaN to
unavailable velocity/effort. Existing JointState ABI is unchanged; consumers that
cannot handle this explicit NaN convention must not connect this node.

Clock policy:

* `receive_realtime`: Descriptor stamp is host reception time on CLOCK_REALTIME,
  **not** simulation acquisition time. It can jump when the host wall clock changes.
* `sim_epoch`: stamp is `sim_epoch_ns + round(sim_time * 1e9)` with overflow checks.
  The configured epoch is an explicit application mapping into an epoch-based time
  domain; it does not establish clock synchronization. Pausing or accelerating the
  simulator means this mapped time no longer tracks host wall time. Applications
  combining real sensor and simulation timestamps must establish an appropriate
  mapping externally. A backwards simulation time is rejected until Stop/Start;
  change the epoch through DeInitialize/Initialize for a new simulation run if needed.

`tick_id` is not a timestamp. This first version does not retain it in the existing
JointState Descriptor, nor does it infer velocity by differentiating positions.

## Buffer ownership and lifecycle

RX allocates no output payload. The application supplies typed JointState descriptors
with mapped, aligned capacity for the configured joints. Overlapping output regions
are rejected. The application must keep their storage alive through DeInitialize.
During delivery the adapter constructs the JointState records in that storage.

The callback's frame reference lasts only for the callback. Its buffer belongs to the
application until the **same descriptor object** is returned at `buffer_slot` through
ProcessFrameDescriptor; a descriptor copy is not a return ticket. Held buffers are never
overwritten, including over Stop/Start. No free buffer drops the current state and
increments `noBuffer`. Returns are allowed during Stop and while ready. DeInitialize
refuses to release its references if buffers remain held; return them and retry.

Network callbacks copy at most 1 MiB into a bounded queue; the worker parses and
converts, then calls the application without holding the node's IO lock. A raw Fabric
subscription is used so parse/size failures can be counted (typed subscriptions hide
parse failures). TX uses the typed Fabric Channel. Late callbacks retain only an
inactive shared inbox, never the node or application buffers.

Stop disables reception and joins delivery before closing Fabric. Every Start creates
a fresh Transport/Session because a closed FabricSession cannot reopen. Callback code
may return buffers, but must not invoke lifecycle methods or destroy the node. Lifecycle
methods called from a callback return BAD_STATE. TX Process calls are serialized with
Stop. A callback exception is counted; its buffer remains held until explicitly returned.

Monitoring exposes received, delivered, published, rejected, dropped, noBuffer,
transportErrors and callbackErrors. Counters are cumulative for the object's lifetime.
No claim is made about remote execution, latency bounds or physical safety controls.

## Host tests and sample

No fake QCNode headers or fake protobuf classes are used. The fake backend replaces
only Fabric Transport; actual Session/Channel, converters, descriptors and lifecycle run.

```sh
cmake -S tests/qsim_host -B build-qsim \
  -DQCNODE_SOURCE_DIR=/path/to/qcnode \
  -DQRB_CONTRACTS_SOURCE_DIR=/path/to/qrb_contracts \
  -DQSIM_SOURCE_DIR=/path/to/qc-robotics/production/simulation \
  -DJSON_INCLUDE_DIR=/path/to/json/include
cmake --build build-qsim -j4
ctest --test-dir build-qsim --output-on-failure
# Repeat with -DQSIM_SANITIZE=ON for ASan/UBSan.
```

The host tests use installed protoc and libprotobuf to generate the real wire schema.
To additionally build the real sample, install the patched QSim SDK and add
`-DQSIM_TEST_REAL_TRANSPORT=ON -DCMAKE_PREFIX_PATH=/prefix`.

```sh
# Receive states for 10 seconds; endpoint is the explicit local test peer.
qsim_adapter_sample tests/sample/qsim/rx.json 10
# Publish one position command, then remain connected for 2 seconds.
qsim_adapter_sample tests/sample/qsim/tx.json 2 1.0 0.0
```

The sample owns aligned host memory to exercise the descriptor API. A device or
cross-process graph must use the platform DMA allocator instead. The sample does not
claim board deployment, a Rizon4 scenario, or a physical closed loop. Yocto packaging
and board acceptance remain separate integration work.

The optional real test starts three processes on localhost TCP port 17447: a test
peer, an RX sample and a TX sample. The peer checks exact command protobuf bytes,
including embedded NUL; RX checks conversion and joint order. This peer is not a
PhysicsNode. For a SDK built with `USE_SYSTEM_ZENOH=ON`, the test harness also accepts
`QSIM_TEST_ZENOH_LIBRARY=/path/to/libzenohc.so` to supply that external link dependency.

To check the production OBJECT target, shared-library linkage, default transport and
QCNodeFactory registration with real framework sources (without unrelated hardware
drivers), configure `tests/qsim_integration` with `QCNODE_SOURCE_DIR`,
`QRB_CONTRACTS_SOURCE_DIR` and `CMAKE_PREFIX_PATH` for the installed QSim/JSON packages.
Build and run CTest there. See [validation record](qsim_validation.md) for the tested
versions and remaining acceptance limits.
