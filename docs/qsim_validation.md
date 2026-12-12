# QSIM adapter validation

Host validation performed on 2026-12-12. This is evidence for the first position-only
adapter implementation, not acceptance of the entire FR or a board/robot integration.

## Environment

* Linux x86_64, GCC 11.4.0, CMake 3.31.6.
* QCNode `ba448d9c92401f6b514bc51665b461b47cfbc366`, with the official SDK custom-type
  extension patch from meta-qcom-robotics-sdk PR #451 applied.
* Real QCNode BufferDescriptor, NodeFrameDescriptor, factory and logger sources;
  no substitutes for framework headers, ABI or protobuf classes.
* qrb_contracts main `aaec5c23a73db4811a08fb1d981d243dfc97fe0f` plus companion JointCommand change.
* QSIM joint schema and Fabric source at `2444db1418aaeda631e2eb64f770e77890238395`,
  with the one-line binary payload fix in `dependencies/qsim-binary-payload.patch`.
* Official zenoh-c 1.0.0 x86_64 Linux shared library; zenoh-cpp 1.0.0
  (`bed01db2726ce7e54c8361109683558b88956f53`). SDK built with USE_SYSTEM_ZENOH.
* protoc and libprotobuf 3.12.4 matched on the host. The SDK render schema used
  protoc's `--experimental_allow_proto3_optional`; the adapter's joint schemas do
  not need this flag. This does not qualify other protobuf versions or the SDK's
  bundled-static distribution. Native joint SDK targets and installed CMake package
  were exercised, not all QSIM components/renderers.
* nlohmann-json 3.11.3 for host tests; packaged 3.10.5 for production target integration.

## Executed checks

| Check | Result |
| --- | --- |
| Companion JointCommand descriptor layout/bounds/name/assignment test | PASS |
| Full qrb_contracts protobuf library generation and compilation | PASS |
| Converter, configuration, RX/TX, open/publish failures, restart, held-buffer ownership, late callback, bounded queue and concurrent Stop host suite | PASS |
| Same host suite under AddressSanitizer and UndefinedBehaviorSanitizer | PASS |
| Production QCNodeQsimAdapter OBJECT library, libQCNode.so and standalone sample build | PASS |
| Creation through the real QCNodeFactory, proving registration survives shared-library linkage | PASS |
| Real Zenoh peer + RX + TX in three separate processes | PASS |
| Same interoperation using the production sample's default transport, without injection | PASS |

The real peer verified a 22-byte command protobuf byte-for-byte, including embedded
zero bytes, then parsed it. The separate RX process decoded a state containing zero
bytes and reordered `b,a` into configured order `a,b`. Both use native QSIM messages.

## Not validated

No Yocto image, ARM cross-build, target board, Rizon4/SO100 physics execution, measured
frequency/latency guarantee, or cross-machine clock synchronization. No velocity or
effort commands. The NaN missing-measurement convention, optional simulation epoch
mapping and CUSTOM_7 allocation require review with graph consumers/integrators.
The formal FR acceptance text remains unavailable; these checks must not be presented
as proof of requirements beyond the agreed position-command/joint-state scope.
