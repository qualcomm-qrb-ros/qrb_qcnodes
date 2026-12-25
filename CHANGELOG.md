# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Lidar QCNode (`QCNodeLidar`, `QC_NODE_TYPE_CUSTOM_6`): a vendor-neutral
  point cloud source. Frames are published as
  `QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t` (`livox_custom`) or
  `QRB::Memory::PointCloudDescriptor_t` (`livox`), with the data of
  livox_ros_driver2 (see below), framed by
  time or by the driver, stamped with CLOCK_REALTIME or the sensor clock.
- `QCNodeLidarIface`: a static library with the `ILidarDriver` interface and
  its factory, linked through `QCNodeLidar`, with a Livox-SDK2 driver
  (MID-360, HAP) built when the SDK is found. The driver configures each
  device from the `lidar_configs` of the SDK configuration file (point data
  type, scan pattern, extrinsics) and switches it to Normal mode, as
  livox_ros_driver2 does.
- Lidar QCNode parity with livox_ros_driver2 for ROS 2 (Jazzy):
  - `livox` point format, the 26 B driver layout with `tag`, `line` and an
    absolute float64 ns `timestamp`;
  - `livox_custom` point format (xfer_format 1): a qrb_contracts
    `Vendor::Livox::CustomMsgDescriptor_t` with the data of
    `livox_ros_driver2::msg::CustomMsg` (`timebase`, `point_num`, `lidar_id`)
    and 20 B `CustomPoint_t` points: `offsetTime` after `timebase`, x/y/z,
    `reflectivity`, `tag`, `line`;
  - the defaults give the livox_ros_driver2 output without any option
    (`msg_MID360_launch.py`, xfer_format 1): `pointFormat` `livox_custom`,
    `frameId` and `imuFrameId` `livox_frame`, `timestampSource` `auto`
    (device time while synced, else CLOCK_REALTIME), `filterZeroPoints` false,
    `imuAccelInG` true; only the livox_ros_driver2 outputs are offered;
  - `auto` timestampSource, the default: the sensor clock while it is synced,
    else the host, as livox_ros_driver2;
  - the `extrinsic_parameter` of `lidar_configs` is applied on the host
    (`applyExtrinsic`, default on);
  - `blind_spot_set` and `dual_emit_en` are sent to the device, and spherical
    (`pcl_data_type` 3) and dual-return data are decoded;
  - the built-in IMU is enabled (`enableImu`, default on) and every sample is
    published as a `QRB::Memory::ImuDescriptor_t` into the `imu` output
    buffers (`imuFrameId`), with acceleration in g like livox_ros_driver2, or
    in m/s^2 with `imuAccelInG` false, orientation (0, 0, 0, 1) and all
    covariances 0; without an `imu` output the samples are only counted;
  - the QCNode buffer model of the RobotBase node: `outputBuffers` gives the
    buffers of the `lidar` (required) and `imu` outputs, `globalBufferIdMap`
    their frame descriptor slots (default `lidar` 0, `imu` 1), and
    `GetOptions()` reports the slots in use as `bufferIdMap`.
- `SampleLidar`, run with `QCNodeSampleApp -t Lidar`.
- Unit tests for the Lidar QCNode against a fake lidar driver.
- Repository documentation: README, contributing guidelines, code of conduct,
  security policy and license.
- RealSense QCNode (`source/Node/realsense`), the counterpart of the realsense2_camera
  ROS 2 node for the D455 and D405 through librealsense2: color, depth, depth aligned to
  color, infra1, infra2, point cloud (qrb_contracts `PointCloudDescriptor_t`, xyz + rgb,
  ordered or not), accel, gyro and united IMU (`none`, `copy`, `linear_interpolation`)
  streams; per-sample frame info (stream, camera serial and name, frame number, sensor
  timestamp and domain, host receive time, depth scale, CameraInfo); CameraInfo,
  extrinsics, IMU info, static TF (qrb_contracts `TransformStamped_t` /
  `TFMessageDescriptor_t`) and device enumeration queries; hardware sync role
  (`interCamSyncMode`) with a one-master-per-sync-group check, `enableSync`, generic
  `<module>.<option>` sensor options with explicit errors; per-stream diagnostics (counts,
  drops, frame counter gaps, measured fps, connection). Its `RealSense` sample measures
  the rates (`hz`), prints the calibration and TF (`info`), publishes every stream, records
  the IMU and a per-sample frame log; `tests/tools/realsense_sync_report.py` reports frame
  delivery and inter-camera synchronization from the frame logs.
- RealSense QCNode: TF published by the node, as realsense2_camera does. `publishTf`
  (default true) delivers the static transforms once per Start as the new
  `QC_REALSENSE_STREAM_TF_STATIC` (`/tf_static`); `tfPublishRate` (Hz, default 0, up to
  1000) above 0 also delivers the same transforms stamped with the current time as
  `QC_REALSENSE_STREAM_TF` (`/tf`) at that rate, from a node thread. The rate has no
  effect without `publishTf`, as in realsense2_camera. Both carry a
  `TFMessageDescriptor_t` in node heap memory. The `RealSense` sample takes
  `publish_tf`, `tf_publish_rate`, `tf_static_topic` and `tf_topic`, and measures and
  echoes the TF streams.
- IMU QCNode (`source/Node/imu`, node type `QC_NODE_TYPE_CUSTOM_4`; CUSTOM_3 is the IPC adapter node of qrb_ros_adapter): the orientation, angular
  velocity and linear acceleration samples of an Xsens MTi inertial sensor through the Xsens Device
  API (XDA), delivered as qrb_contracts `ImuDescriptor_t` samples the way the xsens_mti_ros2_driver
  ROS node fills `sensor_msgs/Imu`: covariances from the configured standard deviations, ids from
  the packet counter of the sensor with the lost samples counted, a time base decided once per run
  (UTC time of the sensor when it is valid, else its sample time, unwrapped over its wraps, or the
  host time), a bounded queue between the sensor and the callback with drop and timeout counters,
  and what the sensor reports (errors, unplugged, reset) logged and counted. The Xsens MTi
  interface is `source/Library/XsensIface`, built from the xspublic sources of the Xsens MTi ROS 2
  driver (`XSPUBLIC_ROOT`; the node is skipped when the repository is added as a whole without it).
  Its `Imu` sample (`qcrun QCNodeSampleApp -n imu0 -t Imu`) with rate measurement (`hz`), DataBroker
  topic and CSV recording, and the unit tests `gtest_NodeImu`, which run against a scripted sensor.
- MsgRecorder sample, point clouds: `ply_every N` writes one PointCloud2 frame in N as a
  binary PLY file, `/tmp/<name>_<topic>_<seq>.ply`, with its valid points and their color
  (`ply_max` files per topic, default 10), for CloudCompare, MeshLab, Open3D or PCL. The
  points CSV (`points_every`) has `r,g,b` columns for a cloud with an rgb field. The Stop
  line of a PointCloud2 topic adds the quality measured on every point: valid points (finite,
  not at the origin) in percent, their range min/avg/max in metres, and the colored points
  in percent of the valid ones.
- RealSense QCNode: the camera control metadata of each frame in `RealSenseFrameInfo_t::metadata`
  (`RealSenseFrameMetadata_t`, as the realsense2_camera `<stream>/metadata` topic): actual
  exposure, gain level, auto exposure, white balance, laser power, emitter mode, actual fps and
  the other `QCRealSenseMetadata_e` values the camera reports, each with a valid flag.
  `GetSensorOptions()` lists every option of every sensor with its current value read from the
  camera, range, default and value description. With `logLevel` INFO the configured
  `sensorOptions` are logged again after `Start()` as the camera runs with them, with a warning
  if the camera kept another value.
- RealSense sample: `echo` prints the metadata of each image and pointcloud frame
  (`actual_exposure=8500 gain_level=16 ...`); `info` prints every sensor option with its current
  value after Start; Init logs the buffers allocated for `buffer_num`.

### Changed
- RealSense QCNode: the camera is driven per sensor instead of through `rs2::pipeline`.
  Interface changes for the users of the first version: image buffers are tagged with
  their `stream`; `alignDepth` delivers the aligned depth in addition to the raw depth;
  `colorFrameId` / `depthFrameId` / `imuFrameId` are replaced by frame ids derived from
  `cameraName` / `baseFrameId`; events carry a `RealSenseFrameInfo_t` at index 1;
  `RealSenseMonitor_t` holds per-stream arrays; `uniteImuMethod` accepts `none`;
  hardware-clock timestamps are mapped to the host time instead of replaced by the
  arrival time.
- RealSense QCNode: `RealSenseFrameInfo_t` has the frame metadata, which changes its size:
  rebuild the users of `RealSense.hpp`.
- RealSense QCNode: `QC_REALSENSE_STREAM_COUNT` is 12 (was 10) with the two TF streams,
  which changes the size of `RealSenseMonitor_t`: rebuild the users of `RealSense.hpp`.
  With the default `publishTf` true, a host gets one `TF_STATIC` event per Start.
- README, RealSense sample: the parameter reference. `QCNodeSampleApp -h` lists the
  application options only, so README now lists those options and every RealSense
  attribute with its type, default, allowed values or range and realsense2_camera parameter,
  grouped by function, and the value rules (only `true` is a true bool).

### Fixed
- RealSense QCNode: a camera with a hardware sync role (`interCamSyncMode` 1 or 2) and color
  only is not synchronized, as the sync signal drives the stereo module and the D455 color is
  locked to it: the color of each camera free-runs and the inter-camera gap (3 to 12 ms with
  five D455) follows the start order. `Initialize()` now warns for a camera with a sync role
  and neither depth nor infrared; README (multi-camera hardware synchronization) says to
  stream depth or infrared on every camera, with measured gaps.
- RealSense QCNode: with `interCamSyncMode` -1 (unchanged, the default), a camera left as
  master or slave by an earlier run kept that role silently, and a slave without a master
  signal delivers its depth and infrared erratically. `Initialize()` now warns when such a
  camera has a sync mode other than 0. README: set `inter_cam_sync_mode` 0 in tests without
  hardware sync.
- RealSense sample, `hz`: `min`, `max`, `std dev`, `average rate` and `window` of the line
  printed every `hz_period` were taken over all the intervals since Start, so one start-up gap
  (e.g. 0.53 s of depth on a D405) kept `max` high until the end of the run. Each
  line now takes the intervals that ended in its period only; the line at Stop still takes all
  the intervals since Start and ends with `since Start`.
- RealSense sample, `hz`: the rates were printed only when a sample arrived, so nothing was
  printed once a stream stopped (e.g. the camera unplugged), and the Stop line `fps` of the
  node, the rate of its last 1 s window, read as the rate at Stop. A timer now prints the rates
  every `hz_period` seconds (new attribute, default 1), with the rate of that period
  (`last <n>s`), or `no new samples for <n>s`
  (as `ros2 topic hz` "no new messages"); at Stop the `fps` is marked `(last 1s stream)`, with
  `ended <n>s before Stop` and `last sample <n>s before Stop` for a stream that had stopped.
- RealSense QCNode: on a D455 streaming color and depth, the depth frame number went back to 0
  once, about 0.5 s after `Start()` (seen in `frame_log` as the depth opened twice): the camera
  stops the depth for about 200 ms when the color starts while the depth streams, to synchronize
  them. `Start()` now starts the depth sensor once the first color frame has arrived (at most
  1 s), so the depth frame numbers are continuous from 0 and the first depth frames are
  synchronized with the color. `Start()` takes about 0.4 s longer.
- RealSense: the `sensorOptions` (`sensor_options`) and `buffer_num` in use could not be checked:
  the node logged an option only when it set it, before the sensors were opened, and nothing
  showed the values the camera runs with, or the buffers allocated (above, under Added).
- MsgRecorder sample: a PointCloud2 holds `width * height` points. An ordered cloud
  (RealSense `ordered_pc`) was counted as `width` points and reported inconsistent, so
  `Stop()` failed, and its points CSV held the first row only. A row may now be padded
  (`row_step` larger than `width * point_step`), as sensor_msgs/PointCloud2 allows.
- RealSense pointcloud recording: the Recorder records nothing from `pointcloud_topic`,
  which carries a `PointCloudDescriptor_t` while the Recorder subscribes to `DataFrames_t`
  (another DataBroker topic of the same name). README and the `RealSense` sample now say to
  record and check the pointcloud with MsgRecorder; MsgRecorder can now write the point
  cloud as PLY files and measure its quality (below, under Added).
- RealSense QCNode: the depth stream stopped after about 16 frames when depth and infrared
  were streamed together (with or without color, `alignDepth` or `enableSync`; on a D405 at
  720p infrared stopped too). `Initialize()` opened and closed each sensor to check the
  profiles, and `Start()` opened it again right away, which the camera does not recover from.
  A sensor is now opened once, by `Initialize()`, and closed by `DeInitialize()`; `Start()`
  and `Stop()` only start and stop it, as realsense2_camera does. An unsupported profile
  combination or a camera used by another process still fails `Initialize()`, and the camera
  is held from `Initialize()` to `DeInitialize()`.
- RealSense sample: the numeric attributes (`buffer_num`, the widths, heights and fps,
  `accel_fps`, `gyro_fps`, `inter_cam_sync_mode`, `timeout_ms`, `tf_publish_rate`) are parsed
  strictly, and an invalid one fails Init with the attribute and the value given, e.g.
  `invalid buffer_num "4abc": an integer from 1 to 16`. `SampleIF::Get()` took "4abc" as 4,
  "2.5" as 2, "010" as 8 (octal) and wrapped "4294967297" to 1 without a word, logged only
  `buffer_num must be 1 to 16` for the values it rejected, and threw on a non-numeric
  `tf_publish_rate` or `inter_cam_sync_mode`. A leading 0 is now decimal; 0x hexadecimal
  is still taken.
- RealSense QCNode: `RealSenseDeviceInfo_t::streams` lists the streams a camera has, enabled
  or not, from `GetDeviceInfo()` and `EnumerateDevices()`. `GetExtrinsics()` of a stream
  the camera lacks returns `QC_STATUS_UNSUPPORTED` (was `QC_STATUS_BAD_ARGUMENTS`, still
  returned for an invalid stream). The `RealSense` sample (`info`) queries the extrinsics of
  the streams the camera has only: on a D405, which has no IMU, it no longer logs
  "ERROR: no extrinsics from depth to accel/gyro". `info` and `list_devices` print the
  streams. `RealSenseDeviceInfo_t` changes size: rebuild the users of `RealSense.hpp`.

[Unreleased]: https://github.com/qualcomm-qrb-ros/qrb_qcnodes/commits/main
