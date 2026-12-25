// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleRealSense.cpp
 * @brief Sample for the RealSense QCNode, runnable with QCNodeSampleApp (-t RealSense).
 *
 * The sample allocates buffer_num DMA buffers for each enabled image stream and the pointcloud,
 * gives them to the RealSense node and starts the camera. For every sample delivered through the
 * node callback it:
 *  - prints it, if echo is true (like `ros2 topic echo`; one IMU sample out of 100), with the
 *    camera control metadata of the frame (as the realsense2_camera <stream>/metadata topic):
 *    the values the camera used for it, e.g. actual_exposure=8500 gain_level=16 auto_exposure=0;
 *  - measures the rate of its stream, if hz is true (like `ros2 topic hz`): once a second, from a
 *    timer every hz_period seconds (default 1), whether samples arrive or not, each enabled
 *    stream prints its configured profile, the average rate, min/max/std dev and number
 *    (window) of the intervals between the samples that ended in that period, and the rate of
 *    the last hz_period seconds, e.g.
 *      rs0: color 640x480    average rate: 30.002  min: 0.032s max: 0.035s std dev: 0.00045s
 *      window: 30    last 1s: 30.000   (on one line);
 *    each period starts over, so that one start-up gap shows in its period only;
 *    a stream without a sample in the last hz_period prints
 *      rs0: color 640x480    no new samples for 3.0s   last 1s: 0.000
 *    (as `ros2 topic hz` "no new messages"). At Stop it prints the same values over all the
 *    intervals since Start, marked "since Start", with "last sample <n>s before Stop" for a
 *    stream that had stopped;
 *  - writes one line per sample to frame_log, if set, for the frame and synchronization checks
 *    (tests/tools/realsense_sync_report.py);
 *  - publishes it on the DataBroker topic of its stream (<stream>_topic), if set, as a
 *    std::shared_ptr<QCBufferDescriptorBase_t> holding the descriptor, for other samples to
 *    consume, and the images as DataFrames_t on <stream>_frames_topic for the QCNode samples
 *    that take images (Recorder, ...). A buffer goes back to the node when the last subscriber
 *    drops it;
 *  - otherwise gives the buffer back to the node at once.
 * With info true it prints, after Initialize, the camera, the CameraInfo of each enabled image
 * stream, the extrinsics and the static transforms (the realsense2_camera latched topics), and,
 * after Start, every sensor option with its current value, read from the camera (as
 * `ros2 param dump`). Init logs the buffers allocated for buffer_num, e.g.
 *   buffer_num 16: color 16 x 921600 B, depth 16 x 614400 B; 23.4 MB of DMA memory
 *
 * A numeric attribute must be a number and nothing more, in its range: an integer is decimal (a
 * leading 0 is not octal) or 0x hexadecimal. An invalid one fails Init() with
 * invalid <attribute> "<value>": <what is expected>.
 *
 * Attributes (realsense2_camera parameter in brackets):
 *   serial       : the camera serial number, default "" (first camera found) [serial_no]
 *   camera_name  : the logical camera name and frame id prefix, default camera [camera_name]
 *   list_devices : print the connected cameras and their streams at Init, default false
 *   info         : print the camera and its streams, CameraInfo, extrinsics (of the streams
 *                  the camera has) and TF at Init, and every sensor option after Start,
 *                  default false
 *   color        : enable the color stream, default true [enable_color]
 *   color_width, color_height, color_fps : default 640, 480, 30 [rgb_camera.color_profile]
 *   color_format : rgb8 (default), bgr8, rgba8, bgra8, yuv422_yuy2 [rgb_camera.color_format]
 *   depth        : enable the depth stream, default true [enable_depth]
 *   depth_width, depth_height, depth_fps : default 640, 480, 30 [depth_module.depth_profile]
 *   infra1, infra2 : enable the left / right IR stream, default false [enable_infra1/2]
 *   infra_width, infra_height, infra_fps : default 640, 480, 30 [depth_module.infra_profile]
 *   infra_format : mono8 (default) or mono16 [depth_module.infra1_format]
 *   align_depth  : also deliver the depth aligned to color, default false [align_depth.enable]
 *   pointcloud   : deliver the point cloud, default false [pointcloud.enable]
 *   pointcloud_texture : color (default) or none [pointcloud.stream_filter]
 *   ordered_pc   : organized point cloud, default false [pointcloud.ordered_pc]
 *   allow_no_texture_points : default false [pointcloud.allow_no_texture_points]
 *   enable_sync  : synchronized framesets, default false [enable_sync]
 *   imu          : enable accel and gyro, default false
 *   accel, gyro  : enable the accel / gyro, default the imu value [enable_accel, enable_gyro]
 *   accel_fps, gyro_fps : default 0 (camera default) [accel_fps, gyro_fps]
 *   unite_imu_method : none, copy (default) or linear_interpolation [unite_imu_method 0/1/2]
 *   raw_imu      : with copy or linear_interpolation, also the accel and gyro, default false
 *   inter_cam_sync_mode : -1 unchanged (default), 0 default, 1 master, 2 slave
 *                  [depth_module.inter_cam_sync_mode]; the camera keeps it until power off:
 *                  set 0 in a test without hardware sync (-1 warns at Init for a mode != 0)
 *                  with 1 or 2, also stream depth or infra1/infra2: the color is synchronized
 *                  through the stereo module (warned at Init otherwise)
 *   sync_group   : the hardware sync group, one master per group, default "default"
 *   sensor_options : <module>.<option>=<value>,... e.g.
 *                  depth_module.exposure=8500,rgb_camera.enable_auto_exposure=0 [<module>.<option>]
 *   publish_tf   : deliver the static transforms (tf_static) at Start, default true [publish_tf]
 *   tf_publish_rate : Hz, > 0 also delivers the same transforms stamped now (tf) at this rate,
 *                  with publish_tf, default 0 [tf_publish_rate]
 *   clock        : realtime (default) or monotonic
 *   buffer_num   : buffers per image stream and for the pointcloud, 1 to 16, default 4
 *   timeout_ms   : time without any sample reported as a timeout, default 1000
 *   hz           : print the rate of each stream every hz_period seconds, default false
 *   hz_period    : seconds between two rate prints, 0.1 to 3600, default 1
 *   echo         : print the samples, default true, or false with hz
 *   <stream>_topic : DataBroker topic of the descriptors of a stream, for color, depth,
 *                  aligned_depth, infra1, infra2, pointcloud, imu, accel, gyro, tf_static and tf,
 *                  default "". tf_static and tf carry a QRB::Memory::TFMessageDescriptor_t (heap
 *                  memory). The DataBroker keeps no message for a later subscriber: tf_static is
 *                  published once per Start, subscribe before, or take tf with tf_publish_rate.
 *                  The pointcloud (a QRB::Memory::PointCloudDescriptor_t) is on pointcloud_topic
 *                  only: record and check it with the MsgRecorder sample (ply_every, points_every),
 *                  not with the Recorder, which takes DataFrames_t and so sees another topic
 *   <stream>_frames_topic : DataBroker topic of DataFrames_t, for color, depth, aligned_depth,
 *                  infra1 and infra2: rgb8 / bgr8 color as a QC ImageDescriptor_t RGB888 /
 *                  BGR888 sharing the buffer, the others as a BufferDescriptor_t; frameId the
 *                  librealsense frame number, default "" (no publish)
 *   imu_file     : write every IMU sample to this CSV file, default "" (none):
 *                  index,frame_number,timestamp_ns,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,stream
 *   frame_log    : write every sample to this CSV file, default "" (none):
 *                  camera_name,serial,stream,frame_number,timestamp_ns,sensor_timestamp_ms,
 *                  timestamp_domain,metadata_sensor_timestamp_us,host_receive_ns
 *   log_level    : the node log level, default ERROR; INFO also logs the sensor_options as set
 *                  at Init and as the camera runs with them after Start. The camera keeps an
 *                  option until it is powered off: one not in sensor_options keeps the value of
 *                  the previous run
 *
 * Examples:
 *   # print color and depth frames
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n rs0 -t RealSense -T 10
 *
 *   # the camera calibration and TF, as the realsense2_camera latched topics
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n rs0 -t RealSense -T 1 -k info -v true -k infra1 -v true \
 *     -k infra2 -v true -k imu -v true
 *
 *   # color, aligned depth, IR, pointcloud and IMU with their rates
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n rs0 -t RealSense -k align_depth -v true \
 *     -k infra1 -v true -k infra2 -v true -k pointcloud -v true -k imu -v true \
 *     -k gyro_fps -v 200 -k accel_fps -v 200 -k unite_imu_method -v linear_interpolation -k hz -v
 * true
 *
 *   # the transforms, as realsense2_camera /tf_static and /tf at 10 Hz
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n rs0 -t RealSense -T 10 -k tf_publish_rate -v 10 \
 *     -k tf_static_topic -v /rs/tf_static -k tf_topic -v /rs/tf -k hz -v true
 *
 *   # two hardware-synchronized D455, master and slave, logged for the sync report
 *   ./bin/qcrun ./bin/QCNodeSampleApp -T 60 \
 *     -n cam1 -t RealSense -k serial -v <SN1> -k camera_name -v cam1 -k inter_cam_sync_mode -v 1 \
 *       -k depth -v false -k infra1 -v true -k infra2 -v true -k hz -v true -k frame_log -v
 * /tmp/cam1.csv \
 *     -n cam2 -t RealSense -k serial -v <SN2> -k camera_name -v cam2 -k inter_cam_sync_mode -v 2 \
 *       -k depth -v false -k infra1 -v true -k infra2 -v true -k hz -v true -k frame_log -v
 * /tmp/cam2.csv
 */

#include "QC/Node/RealSense.hpp"
#include "QC/sample/BufferManager.hpp"
#include "QC/sample/SampleIF.hpp"
#include "QRB/Memory/Sensor/ImuDescriptor.hpp"
#include "QRB/Memory/Sensor/PointCloudDescriptor.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace QC
{
namespace sample
{

using namespace QC::Node;
using QRB::Memory::ImuDescriptor_t;
using QRB::Memory::PointCloudDescriptor_t;

/**
 * @brief What the sample publishes over the DataBroker: the descriptor, kept alive with its buffer
 * for as long as a reference is.
 */
typedef std::shared_ptr<QCBufferDescriptorBase_t> DescriptorRef_t;

class SampleRealSense : public SampleIF
{
public:
    SampleRealSense() = default;
    ~SampleRealSense() = default;

    QCStatus_e Init( std::string name, SampleConfig_t &config ) override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e Deinit() override;

private:
    /**
     * @brief The integer attribute @p key, from @p minV to @p maxV, or @p defaultV if not given.
     * Decimal (a leading 0 is not octal) or 0x hexadecimal, nothing else: SampleIF::Get() would
     * take "4abc" as 4, "010" as 8 and wrap "4294967297" to 1. An invalid value is logged with
     * the value given and sets m_bBadAttribute; defaultV is then returned.
     */
    int64_t GetInteger( SampleConfig_t &config, const char *key, int64_t defaultV, int64_t minV,
                        int64_t maxV );

    /** @brief A uint32_t attribute: GetInteger() from 0 to UINT32_MAX. */
    uint32_t GetU32( SampleConfig_t &config, const char *key, uint32_t defaultV )
    {
        return static_cast<uint32_t>( GetInteger( config, key, defaultV, 0, UINT32_MAX ) );
    }

    /** @brief The real number attribute @p key, finite, as GetInteger(), @p defaultV if not given.
     */
    double GetReal( SampleConfig_t &config, const char *key, double defaultV );

    /**
     * @brief Gives buffers back to the node. Shared with the published descriptors, which a
     * subscriber may drop after the node is gone: the release is then skipped.
     */
    struct Releaser
    {
        std::mutex lock;
        QCNodeIfs *pNode = nullptr;
        std::atomic<uint32_t> errors{ 0 };

        void Release( QCBufferDescriptorBase_t &bufDesc );
    };

    /**
     * @brief Gives one delivered buffer back to the node when destroyed. Shared by everything
     * published for the sample, so the buffer goes back once, when the last of them is dropped.
     */
    struct ReleaseToken
    {
        ReleaseToken( std::shared_ptr<Releaser> releaserIn, const BufferDescriptor_t &buffer )
            : releaser( std::move( releaserIn ) ),
              descriptor( buffer )
        {}
        ~ReleaseToken() { releaser->Release( descriptor ); }

        std::shared_ptr<Releaser> releaser;
        BufferDescriptor_t descriptor; /* the node matches the buffer by address */
    };

    /** @brief The intervals between consecutive samples: count, average, min, max, std dev. */
    struct IntervalStats
    {
        uint64_t count = 0;
        double sum = 0.0; /* seconds */
        double sumSq = 0.0;
        double min = 0.0;
        double max = 0.0;

        void Reset();
        void Add( double dt );
        /* "average rate: ... window: <count>", without a line end. */
        void PrintFields() const;
    };

    /** @brief The rate of one stream, from the arrival times of its samples, as ros2 topic hz.
     * The live line of each hz_period takes the intervals that ended in that period only, so
     * that one start-up gap shows in its period and not until Stop; the Stop line takes all the
     * intervals since Start. */
    struct RateStats
    {
        std::string label; /* the configured profile, e.g. "color 640x480" */
        bool bHaveLast = false;
        std::chrono::steady_clock::time_point last;
        IntervalStats total;  /* since Start */
        IntervalStats period; /* since the last live print */
        uint64_t periodSamples = 0; /* samples since the last live print */

        void Reset();
        /* The next live print takes the samples from now on. */
        void StartPeriod();
        void Add( std::chrono::steady_clock::time_point now );
        void Print( const std::string &sampleName ) const;
        void PrintLive( const std::string &sampleName, std::chrono::steady_clock::time_point now,
                        double periodSec, double configuredSec );
    };

    /** @brief What the sample does with one stream. */
    struct StreamCtx
    {
        bool bEnabled = false;
        RateStats rate;
        /* Steady clock time of the last sample, in ns, 0 before the first: for the Stop line. */
        std::atomic<int64_t> lastSampleNs{ 0 };
        DataPublisher<DescriptorRef_t> pub;
        bool bPub = false;
        DataPublisher<DataFrames_t> framesPub;
        bool bFramesPub = false;
    };

    QCStatus_e AllocateImages( QCRealSenseStream_e stream, const char *encoding, uint32_t width,
                               uint32_t height );
    QCStatus_e AllocateClouds( uint32_t width, uint32_t height, bool bTexture );
    void PrintDevices();
    void PrintInfo();
    void PrintOptions();
    void PrintBuffers();
    void PublishFrames( DataPublisher<DataFrames_t> &pub, const RealSenseImageDescriptor_t &image,
                        const std::shared_ptr<ReleaseToken> &token );
    void OnEvent( const QCNodeEventInfo_t &eventInfo );
    void OnImage( const RealSenseImageDescriptor_t &image, const RealSenseFrameInfo_t *pInfo );
    void OnCloud( const PointCloudDescriptor_t &cloud, const RealSenseFrameInfo_t *pInfo );
    void OnImu( const ImuDescriptor_t &imu, QCRealSenseStream_e stream );
    void OnTf( const QRB::Memory::TFMessageDescriptor_t &tf, QCRealSenseStream_e stream );
    void EchoTf( const QRB::Memory::TFMessageDescriptor_t &tf, QCRealSenseStream_e stream );
    void LogFrame( const RealSenseFrameInfo_t &info );
    void EchoImage( const RealSenseImageDescriptor_t &image, const RealSenseFrameInfo_t *pInfo );
    void EchoCloud( const PointCloudDescriptor_t &cloud, const RealSenseFrameInfo_t *pInfo );
    void EchoImu( const ImuDescriptor_t &imu, QCRealSenseStream_e stream );
    void OnRate( QCRealSenseStream_e stream );
    void RateMain();
    void StopRateThread();
    void PrintRates();
    void FreeBuffers();

private:
    std::unique_ptr<QCNodeIfs> m_node;
    std::shared_ptr<Releaser> m_releaser;
    BufferManager *m_pBufMgr = nullptr;
    /* Sized once in Init() and never resized after the node got references to the elements. */
    std::vector<RealSenseImageDescriptor_t> m_images;
    std::vector<PointCloudDescriptor_t> m_clouds;

    bool m_bEcho = true;
    bool m_bHz = false;
    bool m_bInfo = false;
    bool m_bBadAttribute = false; /* An attribute of Init() is invalid */
    uint32_t m_bufferNum = 4;
    StreamCtx m_streams[QC_REALSENSE_STREAM_COUNT];
    /* hz: the rates are updated from the node callback and printed once a second by the rate
     * thread, whether samples arrive or not, under m_rateLock. */
    std::mutex m_rateLock;
    std::condition_variable m_rateCv;
    std::thread m_rateThread;
    bool m_bRateRunning = false;
    double m_hzPeriod = 1.0; /* seconds between two rate prints */
    std::chrono::steady_clock::time_point m_lastRatePrint;
    uint64_t m_imuCount = 0;

    /* Written from the node callback, which the node serializes. */
    FILE *m_pImuFile = nullptr;
    FILE *m_pFrameLog = nullptr;

    static constexpr uint64_t kImuEchoEvery = 100;
};

void SampleRealSense::Releaser::Release( QCBufferDescriptorBase_t &bufDesc )
{
    std::lock_guard<std::mutex> guard( lock );
    if ( nullptr != pNode )
    {
        NodeFrameDescriptorFlat<1> frameDesc;
        (void) frameDesc.SetBuffer( 0, bufDesc );
        if ( QC_STATUS_OK != pNode->ProcessFrameDescriptor( frameDesc ) )
        {
            errors++;
        }
    }
}

int64_t SampleRealSense::GetInteger( SampleConfig_t &config, const char *key, int64_t defaultV,
                                     int64_t minV, int64_t maxV )
{
    int64_t value = defaultV;
    if ( 0 < config.count( key ) )
    {
        const std::string text = Get( config, key, "" );
        const char *p = text.c_str();
        while ( ( ' ' == *p ) || ( '\t' == *p ) )
        {
            p++;
        }
        const bool bNegative = ( '-' == *p );
        if ( ( '-' == *p ) || ( '+' == *p ) )
        {
            p++;
        }
        int base = 10;
        if ( ( '0' == p[0] ) && ( ( 'x' == p[1] ) || ( 'X' == p[1] ) ) )
        {
            base = 16;
            p += 2;
        }
        // A digit of the base right after the sign and 0x: strtoull() would skip spaces, take
        // its own sign, and give 0 for no digit at all.
        const bool bDigit = ( 16 == base )
                                    ? ( 0 != std::isxdigit( static_cast<unsigned char>( *p ) ) )
                                    : ( 0 != std::isdigit( static_cast<unsigned char>( *p ) ) );
        char *pEnd = nullptr;
        errno = 0;
        const unsigned long long magnitude = bDigit ? std::strtoull( p, &pEnd, base ) : 0;
        const bool bOverflow =
                ( ERANGE == errno ) || ( magnitude > static_cast<unsigned long long>( INT64_MAX ) );
        while ( bDigit && ( ( ' ' == *pEnd ) || ( '\t' == *pEnd ) ) )
        {
            pEnd++;
        }
        const int64_t parsed =
                bNegative ? -static_cast<int64_t>( magnitude ) : static_cast<int64_t>( magnitude );
        if ( ( false == bDigit ) || ( '\0' != *pEnd ) || bOverflow || ( parsed < minV ) ||
             ( parsed > maxV ) )
        {
            QC_ERROR( "invalid %s \"%s\": an integer from %" PRId64 " to %" PRId64, key,
                      text.c_str(), minV, maxV );
            m_bBadAttribute = true;
        }
        else
        {
            value = parsed;
        }
    }
    return value;
}

double SampleRealSense::GetReal( SampleConfig_t &config, const char *key, double defaultV )
{
    double value = defaultV;
    if ( 0 < config.count( key ) )
    {
        const std::string text = Get( config, key, "" );
        char *pEnd = nullptr;
        errno = 0;
        const double parsed = std::strtod( text.c_str(), &pEnd );
        while ( ( nullptr != pEnd ) && ( ( ' ' == *pEnd ) || ( '\t' == *pEnd ) ) )
        {
            pEnd++;
        }
        if ( text.empty() || ( pEnd == text.c_str() ) || ( '\0' != *pEnd ) || ( ERANGE == errno ) ||
             ( false == std::isfinite( parsed ) ) )
        {
            QC_ERROR( "invalid %s \"%s\": a number", key, text.c_str() );
            m_bBadAttribute = true;
        }
        else
        {
            value = parsed;
        }
    }
    return value;
}

QCStatus_e SampleRealSense::Init( std::string name, SampleConfig_t &config )
{
    QCStatus_e ret = SampleIF::Init( name, QC_NODE_TYPE_REALSENSE );
    DataTree dt;
    bool bAlign = false;
    bool bPointcloud = false;
    bool bTexture = true;
    uint32_t colorWidth = 640;
    uint32_t colorHeight = 480;
    uint32_t depthWidth = 640;
    uint32_t depthHeight = 480;
    uint32_t infraWidth = 640;
    uint32_t infraHeight = 480;
    std::string colorFormat;
    std::string infraFormat;

    if ( QC_STATUS_OK == ret )
    {
        const bool bImu = Get( config, "imu", false );
        const bool bAccel = Get( config, "accel", bImu );
        const bool bGyro = Get( config, "gyro", bImu );
        const std::string unite = Get( config, "unite_imu_method", "copy" );
        const bool bRawImu = Get( config, "raw_imu", false );
        const bool bUnited = bAccel && bGyro && ( "none" != unite );
        // The numbers are parsed strictly here; their meaning is checked by the node.
        const uint32_t colorFps = GetU32( config, "color_fps", 30 );
        const uint32_t depthFps = GetU32( config, "depth_fps", 30 );
        const uint32_t infraFps = GetU32( config, "infra_fps", 30 );
        const uint32_t gyroFps = GetU32( config, "gyro_fps", 0 );
        const uint32_t accelFps = GetU32( config, "accel_fps", 0 );
        const bool bPublishTf = Get( config, "publish_tf", true );
        const double tfRate = GetReal( config, "tf_publish_rate", 0.0 );

        m_bHz = Get( config, "hz", false );
        m_hzPeriod = GetReal( config, "hz_period", 1.0 );
        if ( ( m_hzPeriod < 0.1 ) || ( m_hzPeriod > 3600.0 ) )
        {
            QC_ERROR( "invalid hz_period \"%s\": seconds from 0.1 to 3600",
                      Get( config, "hz_period", "" ).c_str() );
            m_bBadAttribute = true;
        }
        m_bEcho = Get( config, "echo", !m_bHz );
        m_bInfo = Get( config, "info", false );
        m_bufferNum = static_cast<uint32_t>(
                GetInteger( config, "buffer_num", 4, 1, QC_REALSENSE_MAX_BUFFERS ) );
        bAlign = Get( config, "align_depth", false );
        bPointcloud = Get( config, "pointcloud", false );
        bTexture = ( "none" != Get( config, "pointcloud_texture", "color" ) );
        colorWidth = GetU32( config, "color_width", 640 );
        colorHeight = GetU32( config, "color_height", 480 );
        depthWidth = GetU32( config, "depth_width", 640 );
        depthHeight = GetU32( config, "depth_height", 480 );
        infraWidth = GetU32( config, "infra_width", 640 );
        infraHeight = GetU32( config, "infra_height", 480 );
        colorFormat = Get( config, "color_format", QC_REALSENSE_ENCODING_RGB8 );
        infraFormat = Get( config, "infra_format", QC_REALSENSE_ENCODING_MONO8 );

        StreamCtx *s = m_streams;
        s[QC_REALSENSE_STREAM_COLOR].bEnabled = Get( config, "color", true );
        s[QC_REALSENSE_STREAM_DEPTH].bEnabled = Get( config, "depth", true );
        s[QC_REALSENSE_STREAM_ALIGNED_DEPTH_TO_COLOR].bEnabled = bAlign;
        s[QC_REALSENSE_STREAM_INFRA1].bEnabled = Get( config, "infra1", false );
        s[QC_REALSENSE_STREAM_INFRA2].bEnabled = Get( config, "infra2", false );
        s[QC_REALSENSE_STREAM_POINTCLOUD].bEnabled = bPointcloud;
        s[QC_REALSENSE_STREAM_ACCEL].bEnabled = bAccel && ( ( false == bUnited ) || bRawImu );
        s[QC_REALSENSE_STREAM_GYRO].bEnabled = bGyro && ( ( false == bUnited ) || bRawImu );
        s[QC_REALSENSE_STREAM_IMU].bEnabled = bUnited;
        s[QC_REALSENSE_STREAM_TF_STATIC].bEnabled = bPublishTf;
        s[QC_REALSENSE_STREAM_TF].bEnabled = bPublishTf && ( tfRate > 0.0 );

        // The configured profiles printed with the measured rates.
        auto res = []( uint32_t w, uint32_t h ) {
            return std::to_string( w ) + "x" + std::to_string( h );
        };
        auto hz = []( const char *label, uint32_t fps ) {
            return ( 0 == fps ) ? std::string( label )
                                : std::string( label ) + " " + std::to_string( fps ) + "Hz";
        };
        s[QC_REALSENSE_STREAM_COLOR].rate.label = "color " + res( colorWidth, colorHeight );
        s[QC_REALSENSE_STREAM_DEPTH].rate.label = "depth " + res( depthWidth, depthHeight );
        s[QC_REALSENSE_STREAM_ALIGNED_DEPTH_TO_COLOR].rate.label =
                "aligned " + res( colorWidth, colorHeight );
        s[QC_REALSENSE_STREAM_INFRA1].rate.label = "infra1 " + res( infraWidth, infraHeight );
        s[QC_REALSENSE_STREAM_INFRA2].rate.label = "infra2 " + res( infraWidth, infraHeight );
        s[QC_REALSENSE_STREAM_POINTCLOUD].rate.label = "pointcloud";
        s[QC_REALSENSE_STREAM_ACCEL].rate.label = hz( "accel", accelFps );
        s[QC_REALSENSE_STREAM_GYRO].rate.label = hz( "gyro", gyroFps );
        s[QC_REALSENSE_STREAM_IMU].rate.label = hz( "imu", gyroFps );
        s[QC_REALSENSE_STREAM_TF_STATIC].rate.label = "tf_static";
        {
            char tfLabel[32];
            (void) snprintf( tfLabel, sizeof( tfLabel ), "tf %gHz", tfRate );
            s[QC_REALSENSE_STREAM_TF].rate.label = tfLabel;
        }

        dt.Set<std::string>( "static.name", name );
        dt.Set<uint32_t>( "static.id", m_nodeId.id );
        dt.Set<std::string>( "static.logLevel", Get( config, "log_level", "ERROR" ) );
        dt.Set<std::string>( "static.serial", Get( config, "serial", "" ) );
        dt.Set<std::string>( "static.cameraName", Get( config, "camera_name", "camera" ) );
        dt.Set<bool>( "static.enableColor", s[QC_REALSENSE_STREAM_COLOR].bEnabled );
        dt.Set<uint32_t>( "static.colorWidth", colorWidth );
        dt.Set<uint32_t>( "static.colorHeight", colorHeight );
        dt.Set<uint32_t>( "static.colorFps", colorFps );
        dt.Set<std::string>( "static.colorEncoding", colorFormat );
        dt.Set<bool>( "static.enableDepth", s[QC_REALSENSE_STREAM_DEPTH].bEnabled );
        dt.Set<uint32_t>( "static.depthWidth", depthWidth );
        dt.Set<uint32_t>( "static.depthHeight", depthHeight );
        dt.Set<uint32_t>( "static.depthFps", depthFps );
        dt.Set<bool>( "static.enableInfra1", s[QC_REALSENSE_STREAM_INFRA1].bEnabled );
        dt.Set<bool>( "static.enableInfra2", s[QC_REALSENSE_STREAM_INFRA2].bEnabled );
        dt.Set<uint32_t>( "static.infraWidth", infraWidth );
        dt.Set<uint32_t>( "static.infraHeight", infraHeight );
        dt.Set<uint32_t>( "static.infraFps", infraFps );
        dt.Set<std::string>( "static.infraEncoding", infraFormat );
        dt.Set<bool>( "static.alignDepth", bAlign );
        dt.Set<bool>( "static.enablePointcloud", bPointcloud );
        dt.Set<std::string>( "static.pointcloudTexture", bTexture ? "color" : "none" );
        dt.Set<bool>( "static.orderedPointcloud", Get( config, "ordered_pc", false ) );
        dt.Set<bool>( "static.allowNoTexturePoints",
                      Get( config, "allow_no_texture_points", false ) );
        dt.Set<bool>( "static.enableSync", Get( config, "enable_sync", false ) );
        dt.Set<bool>( "static.enableAccel", bAccel );
        dt.Set<bool>( "static.enableGyro", bGyro );
        dt.Set<uint32_t>( "static.accelFps", accelFps );
        dt.Set<uint32_t>( "static.gyroFps", gyroFps );
        dt.Set<std::string>( "static.uniteImuMethod", unite );
        dt.Set<bool>( "static.rawImu", bRawImu );
        dt.Set<int32_t>( "static.interCamSyncMode",
                         static_cast<int32_t>( GetInteger( config, "inter_cam_sync_mode", -1,
                                                           INT32_MIN, INT32_MAX ) ) );
        dt.Set<std::string>( "static.syncGroup", Get( config, "sync_group", "default" ) );
        dt.Set<bool>( "static.publishTf", bPublishTf );
        dt.Set<double>( "static.tfPublishRate", tfRate );
        dt.Set<std::string>( "static.sensorOptions", Get( config, "sensor_options", "" ) );
        dt.Set<std::string>( "static.clock", Get( config, "clock", "realtime" ) );
        dt.Set<uint32_t>( "static.timeoutMs", GetU32( config, "timeout_ms", 1000 ) );

        if ( m_bBadAttribute )
        {
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
        if ( Get( config, "list_devices", false ) )
        {
            PrintDevices();
        }

        // The DataBroker topics: <stream>_topic and, for the images, <stream>_frames_topic.
        static const struct
        {
            QCRealSenseStream_e stream;
            const char *key;
            bool bFrames;
        } kTopics[] = { { QC_REALSENSE_STREAM_COLOR, "color", true },
                        { QC_REALSENSE_STREAM_DEPTH, "depth", true },
                        { QC_REALSENSE_STREAM_ALIGNED_DEPTH_TO_COLOR, "aligned_depth", true },
                        { QC_REALSENSE_STREAM_INFRA1, "infra1", true },
                        { QC_REALSENSE_STREAM_INFRA2, "infra2", true },
                        { QC_REALSENSE_STREAM_POINTCLOUD, "pointcloud", false },
                        { QC_REALSENSE_STREAM_IMU, "imu", false },
                        { QC_REALSENSE_STREAM_ACCEL, "accel", false },
                        { QC_REALSENSE_STREAM_GYRO, "gyro", false },
                        { QC_REALSENSE_STREAM_TF_STATIC, "tf_static", false },
                        { QC_REALSENSE_STREAM_TF, "tf", false } };
        for ( const auto &t : kTopics )
        {
            StreamCtx &ctx = m_streams[t.stream];
            const std::string topic = Get( config, std::string( t.key ) + "_topic", "" );
            if ( ( QC_STATUS_OK == ret ) && ( false == topic.empty() ) )
            {
                ret = ctx.pub.Init( name, topic );
                ctx.bPub = ( QC_STATUS_OK == ret );
            }
            const std::string framesTopic =
                    t.bFrames ? Get( config, std::string( t.key ) + "_frames_topic", "" ) : "";
            if ( ( QC_STATUS_OK == ret ) && ( false == framesTopic.empty() ) )
            {
                ret = ctx.framesPub.Init( name, framesTopic );
                ctx.bFramesPub = ( QC_STATUS_OK == ret );
            }
        }

        const std::string imuFile = Get( config, "imu_file", "" );
        if ( ( QC_STATUS_OK == ret ) && ( false == imuFile.empty() ) )
        {
            m_pImuFile = fopen( imuFile.c_str(), "w" );
            if ( nullptr == m_pImuFile )
            {
                QC_ERROR( "failed to create imu_file %s", imuFile.c_str() );
                ret = QC_STATUS_FAIL;
            }
            else
            {
                fprintf( m_pImuFile, "index,frame_number,timestamp_ns,gyro_x,gyro_y,gyro_z,"
                                     "accel_x,accel_y,accel_z,stream\n" );
            }
        }
        const std::string frameLog = Get( config, "frame_log", "" );
        if ( ( QC_STATUS_OK == ret ) && ( false == frameLog.empty() ) )
        {
            m_pFrameLog = fopen( frameLog.c_str(), "w" );
            if ( nullptr == m_pFrameLog )
            {
                QC_ERROR( "failed to create frame_log %s", frameLog.c_str() );
                ret = QC_STATUS_FAIL;
            }
            else
            {
                fprintf( m_pFrameLog, "camera_name,serial,stream,frame_number,timestamp_ns,"
                                      "sensor_timestamp_ms,timestamp_domain,"
                                      "metadata_sensor_timestamp_us,host_receive_ns\n" );
            }
        }
    }

    /* The DMA buffers the node copies the samples into. The vectors are sized once here and
     * never resized, as the node keeps references to their elements. */
    if ( QC_STATUS_OK == ret )
    {
        m_pBufMgr = BufferManager::Get( m_nodeId );
        if ( nullptr == m_pBufMgr )
        {
            QC_ERROR( "failed to get the buffer manager" );
            ret = QC_STATUS_NOMEM;
        }
    }
    if ( QC_STATUS_OK == ret )
    {
        m_images.clear();
        m_images.reserve( 5 * m_bufferNum );
        m_clouds.clear();
        m_clouds.reserve( m_bufferNum );
        if ( m_streams[QC_REALSENSE_STREAM_COLOR].bEnabled )
        {
            ret = AllocateImages( QC_REALSENSE_STREAM_COLOR, colorFormat.c_str(), colorWidth,
                                  colorHeight );
        }
    }
    if ( ( QC_STATUS_OK == ret ) && m_streams[QC_REALSENSE_STREAM_DEPTH].bEnabled )
    {
        ret = AllocateImages( QC_REALSENSE_STREAM_DEPTH, QC_REALSENSE_ENCODING_16UC1, depthWidth,
                              depthHeight );
    }
    if ( ( QC_STATUS_OK == ret ) && bAlign )
    {
        // An aligned depth image has the color resolution.
        ret = AllocateImages( QC_REALSENSE_STREAM_ALIGNED_DEPTH_TO_COLOR,
                              QC_REALSENSE_ENCODING_16UC1, colorWidth, colorHeight );
    }
    for ( QCRealSenseStream_e ir : { QC_REALSENSE_STREAM_INFRA1, QC_REALSENSE_STREAM_INFRA2 } )
    {
        if ( ( QC_STATUS_OK == ret ) && m_streams[ir].bEnabled )
        {
            ret = AllocateImages( ir, infraFormat.c_str(), infraWidth, infraHeight );
        }
    }
    if ( ( QC_STATUS_OK == ret ) && bPointcloud )
    {
        ret = AllocateClouds( depthWidth, depthHeight, bTexture );
    }

    if ( QC_STATUS_OK == ret )
    {
        ret = QCNodeFactory::CreateNode( QC_NODE_TYPE_REALSENSE, m_node );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to create the RealSense node: %d", ret );
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        QCNodeInit_t nodeInit;
        nodeInit.config = dt.Dump();
        nodeInit.callback = std::bind( &SampleRealSense::OnEvent, this, std::placeholders::_1 );
        for ( RealSenseImageDescriptor_t &image : m_images )
        {
            nodeInit.buffers.push_back( image );
        }
        for ( PointCloudDescriptor_t &cloud : m_clouds )
        {
            nodeInit.buffers.push_back( cloud );
        }

        ret = m_node->Initialize( nodeInit );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to initialize the RealSense node: %d", ret );
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        m_releaser = std::make_shared<Releaser>();
        m_releaser->pNode = m_node.get();
        PrintBuffers();
        if ( m_bInfo )
        {
            PrintInfo();
        }
    }
    else
    {
        m_node.reset();
        FreeBuffers();
        for ( FILE **ppFile : { &m_pImuFile, &m_pFrameLog } )
        {
            if ( nullptr != *ppFile )
            {
                (void) fclose( *ppFile );
                *ppFile = nullptr;
            }
        }
    }

    return ret;
}

QCStatus_e SampleRealSense::AllocateImages( QCRealSenseStream_e stream, const char *encoding,
                                            uint32_t width, uint32_t height )
{
    QCStatus_e ret = QC_STATUS_OK;
    const uint32_t step = width * RealSenseEncodingBytesPerPixel( encoding );

    if ( 0 == step )
    {
        QC_ERROR( "%s: unknown encoding %s", RealSenseStreamName( stream ), encoding );
        ret = QC_STATUS_BAD_ARGUMENTS;
    }
    for ( uint32_t i = 0; ( i < m_bufferNum ) && ( QC_STATUS_OK == ret ); i++ )
    {
        m_images.emplace_back();
        RealSenseImageDescriptor_t &image = m_images.back();
        ret = m_pBufMgr->Allocate(
                BufferProps_t( static_cast<size_t>( step ) * height, QC_MEMORY_ALLOCATOR_DMA ),
                image );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to allocate %s buffer %u: %d", RealSenseStreamName( stream ), i,
                      ret );
            m_images.pop_back();
        }
        else
        {
            image.offset = 0;
            image.validSize = 0;
            image.stream = stream;
            image.width = width;
            image.height = height;
            image.step = step;
            (void) image.encoding.Assign( encoding );
        }
    }

    return ret;
}

QCStatus_e SampleRealSense::AllocateClouds( uint32_t width, uint32_t height, bool bTexture )
{
    QCStatus_e ret = QC_STATUS_OK;
    // The largest cloud: an ordered one, one point per depth pixel.
    const size_t size = static_cast<size_t>( width ) * height * RealSensePointStep( bTexture );

    for ( uint32_t i = 0; ( i < m_bufferNum ) && ( QC_STATUS_OK == ret ); i++ )
    {
        m_clouds.emplace_back();
        PointCloudDescriptor_t &cloud = m_clouds.back();
        ret = m_pBufMgr->Allocate( BufferProps_t( size, QC_MEMORY_ALLOCATOR_DMA ), cloud );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to allocate pointcloud buffer %u: %d", i, ret );
            m_clouds.pop_back();
        }
        else
        {
            cloud.offset = 0;
            cloud.validSize = 0;
        }
    }

    return ret;
}

namespace
{
/** @brief The streams of a camera, e.g. "color, depth, infra1, ...", as RealSense names them. */
std::string StreamList( const RealSenseDeviceInfo_t &dev )
{
    std::string list;
    for ( QCRealSenseStream_e s : dev.streams )
    {
        list += ( list.empty() ? "" : ", " ) + std::string( RealSenseStreamName( s ) );
    }
    return list;
}

bool HasStream( const RealSenseDeviceInfo_t &dev, QCRealSenseStream_e stream )
{
    return dev.streams.end() != std::find( dev.streams.begin(), dev.streams.end(), stream );
}

/**
 * @brief The camera control metadata of a frame for the echo line, e.g.
 * ", actual_exposure=8500 gain_level=16 auto_exposure=0 ...", or "" if the camera reports none.
 */
std::string MetadataText( const RealSenseFrameInfo_t *pInfo )
{
    std::string text;
    if ( nullptr != pInfo )
    {
        for ( int i = 0; i < QC_REALSENSE_METADATA_COUNT; i++ )
        {
            if ( pInfo->metadata.bValid[i] )
            {
                text += ( text.empty() ? ", " : " " ) +
                        std::string(
                                RealSenseMetadataName( static_cast<QCRealSenseMetadata_e>( i ) ) ) +
                        "=" + std::to_string( pInfo->metadata.value[i] );
            }
        }
    }
    return text;
}
}   // namespace

void SampleRealSense::PrintDevices()
{
    std::vector<RealSenseDeviceInfo_t> devices;
    if ( QC_STATUS_OK == RealSense::EnumerateDevices( devices ) )
    {
        printf( "%s: %u RealSense camera(s)\n", m_name.c_str(),
                static_cast<uint32_t>( devices.size() ) );
        for ( const RealSenseDeviceInfo_t &d : devices )
        {
            printf( "%s:   %s serial %s firmware %s usb %s port %s sync mode %d\n", m_name.c_str(),
                    d.name.c_str(), d.serial.c_str(), d.firmware.c_str(), d.usbType.c_str(),
                    d.physicalPort.c_str(), d.interCamSyncMode );
            printf( "%s:     streams %s\n", m_name.c_str(), StreamList( d ).c_str() );
        }
    }
    else
    {
        printf( "%s: failed to enumerate the RealSense cameras\n", m_name.c_str() );
    }
}

void SampleRealSense::PrintInfo()
{
    RealSense *pRs = dynamic_cast<RealSense *>( m_node.get() );
    RealSenseDeviceInfo_t dev;
    const char *n = m_name.c_str();

    if ( ( nullptr == pRs ) || ( QC_STATUS_OK != pRs->GetDeviceInfo( dev ) ) )
    {
        return;
    }
    std::string modules;
    for ( const std::string &m : dev.sensors )
    {
        modules += ( modules.empty() ? "" : ", " ) + m;
    }
    printf( "%s: camera '%s' = %s serial %s firmware %s product %s usb %s port %s\n", n,
            dev.cameraName.c_str(), dev.name.c_str(), dev.serial.c_str(), dev.firmware.c_str(),
            dev.productId.c_str(), dev.usbType.c_str(), dev.physicalPort.c_str() );
    printf( "%s: modules %s, depth unit %f m, sync group %s mode %d\n", n, modules.c_str(),
            static_cast<double>( dev.depthScale ), dev.syncGroup.c_str(), dev.interCamSyncMode );
    printf( "%s: streams %s\n", n, StreamList( dev ).c_str() );

    for ( int s = QC_REALSENSE_STREAM_COLOR; s < QC_REALSENSE_STREAM_COUNT; s++ )
    {
        const QCRealSenseStream_e stream = static_cast<QCRealSenseStream_e>( s );
        const bool bNoCameraInfo = ( QC_REALSENSE_STREAM_ACCEL == stream ) ||
                                   ( QC_REALSENSE_STREAM_GYRO == stream ) ||
                                   ( QC_REALSENSE_STREAM_IMU == stream ) ||
                                   ( QC_REALSENSE_STREAM_TF_STATIC == stream ) ||
                                   ( QC_REALSENSE_STREAM_TF == stream );
        RealSenseCameraInfo_t ci;
        if ( m_streams[s].bEnabled && ( false == bNoCameraInfo ) &&
             ( QC_STATUS_OK == pRs->GetCameraInfo( stream, ci ) ) )
        {
            printf( "%s: camera_info %s %ux%u frame %s %s K [%.3f %.3f %.3f; %.3f %.3f %.3f] "
                    "D [%.5f %.5f %.5f %.5f %.5f] P[3] %.4f\n",
                    n, RealSenseStreamName( stream ), ci.width, ci.height, ci.frameId.CStr(),
                    ci.distortionModel.CStr(), ci.K[0], ci.K[1], ci.K[2], ci.K[3], ci.K[4], ci.K[5],
                    ci.D[0], ci.D[1], ci.D[2], ci.D[3], ci.D[4], ci.P[3] );
        }
    }

    // realsense2_camera extrinsics/depth_to_<stream>, for the streams the camera has, enabled
    // or not (e.g. no accel or gyro on a D405).
    for ( QCRealSenseStream_e to :
          { QC_REALSENSE_STREAM_COLOR, QC_REALSENSE_STREAM_INFRA1, QC_REALSENSE_STREAM_INFRA2,
            QC_REALSENSE_STREAM_ACCEL, QC_REALSENSE_STREAM_GYRO } )
    {
        RealSenseExtrinsics_t ex;
        if ( HasStream( dev, QC_REALSENSE_STREAM_DEPTH ) && HasStream( dev, to ) &&
             ( QC_STATUS_OK == pRs->GetExtrinsics( QC_REALSENSE_STREAM_DEPTH, to, ex ) ) )
        {
            printf( "%s: extrinsics depth_to_%s translation (%.5f, %.5f, %.5f) rotation "
                    "[%.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f]\n",
                    n, RealSenseStreamName( to ), static_cast<double>( ex.translation[0] ),
                    static_cast<double>( ex.translation[1] ),
                    static_cast<double>( ex.translation[2] ), static_cast<double>( ex.rotation[0] ),
                    static_cast<double>( ex.rotation[1] ), static_cast<double>( ex.rotation[2] ),
                    static_cast<double>( ex.rotation[3] ), static_cast<double>( ex.rotation[4] ),
                    static_cast<double>( ex.rotation[5] ), static_cast<double>( ex.rotation[6] ),
                    static_cast<double>( ex.rotation[7] ), static_cast<double>( ex.rotation[8] ) );
        }
    }

    for ( QCRealSenseStream_e imu : { QC_REALSENSE_STREAM_ACCEL, QC_REALSENSE_STREAM_GYRO } )
    {
        RealSenseImuInfo_t info;
        if ( ( m_streams[imu].bEnabled || m_streams[QC_REALSENSE_STREAM_IMU].bEnabled ) &&
             ( QC_STATUS_OK == pRs->GetImuInfo( imu, info ) ) )
        {
            printf( "%s: imu_info %s %s noise (%.3g, %.3g, %.3g) bias (%.3g, %.3g, %.3g)\n", n,
                    RealSenseStreamName( imu ), info.bValid ? "calibrated" : "not calibrated",
                    info.noiseVariances[0], info.noiseVariances[1], info.noiseVariances[2],
                    info.biasVariances[0], info.biasVariances[1], info.biasVariances[2] );
        }
    }

    std::vector<QRB::Memory::TransformStamped_t> tfs;
    if ( QC_STATUS_OK == pRs->GetStaticTransforms( tfs ) )
    {
        for ( const QRB::Memory::TransformStamped_t &tf : tfs )
        {
            const auto &t = tf.transform.translation;
            const auto &q = tf.transform.rotation;
            printf( "%s: tf_static %s -> %s translation (%.5f, %.5f, %.5f) rotation (%.5f, %.5f, "
                    "%.5f, %.5f)\n",
                    n, tf.frameId.CStr(), tf.childFrameId.CStr(), t.x, t.y, t.z, q.x, q.y, q.z,
                    q.w );
        }
    }
    fflush( stdout );
}

void SampleRealSense::PrintBuffers()
{
    std::string text;
    double total = 0.0;

    for ( int s = QC_REALSENSE_STREAM_COLOR; s < QC_REALSENSE_STREAM_COUNT; s++ )
    {
        const QCRealSenseStream_e stream = static_cast<QCRealSenseStream_e>( s );
        uint32_t count = 0;
        size_t size = 0;
        if ( QC_REALSENSE_STREAM_POINTCLOUD == stream )
        {
            count = static_cast<uint32_t>( m_clouds.size() );
            size = m_clouds.empty() ? 0u : m_clouds.front().size;
        }
        else
        {
            for ( const RealSenseImageDescriptor_t &image : m_images )
            {
                if ( stream == image.stream )
                {
                    count++;
                    size = image.size;
                }
            }
        }
        if ( count > 0u )
        {
            text += ( text.empty() ? "" : ", " ) + std::string( RealSenseStreamName( stream ) ) +
                    " " + std::to_string( count ) + " x " + std::to_string( size ) + " B";
            total += static_cast<double>( count ) * static_cast<double>( size );
        }
    }
    QC_INFO( "buffer_num %u: %s; %.1f MB of DMA memory", m_bufferNum,
             text.empty() ? "no buffer" : text.c_str(), total / ( 1024.0 * 1024.0 ) );
}

void SampleRealSense::PrintOptions()
{
    RealSense *pRs = dynamic_cast<RealSense *>( m_node.get() );
    std::vector<RealSenseOptionInfo_t> options;
    const char *n = m_name.c_str();

    if ( ( nullptr == pRs ) || ( QC_STATUS_OK != pRs->GetSensorOptions( options ) ) )
    {
        printf( "%s: failed to read the sensor options\n", n );
    }
    else
    {
        printf( "%s: %u sensor options after Start\n", n, static_cast<uint32_t>( options.size() ) );
        for ( const RealSenseOptionInfo_t &o : options )
        {
            if ( false == o.bReadable )
            {
                printf( "%s: option %s.%s not readable\n", n, o.module.c_str(), o.option.c_str() );
                continue;
            }
            const std::string text =
                    o.valueDescription.empty() ? std::string() : " (" + o.valueDescription + ")";
            printf( "%s: option %s.%s = %g%s, range [%g, %g] step %g default %g%s\n", n,
                    o.module.c_str(), o.option.c_str(), static_cast<double>( o.value ),
                    text.c_str(), static_cast<double>( o.min ), static_cast<double>( o.max ),
                    static_cast<double>( o.step ), static_cast<double>( o.def ),
                    o.bReadOnly ? ", read only" : "" );
        }
    }
    fflush( stdout );
}

QCStatus_e SampleRealSense::Start()
{
    m_imuCount = 0;
    {
        std::lock_guard<std::mutex> lock( m_rateLock );
        for ( StreamCtx &ctx : m_streams )
        {
            ctx.rate.Reset();
            ctx.lastSampleNs = 0;
        }
        m_lastRatePrint = std::chrono::steady_clock::now();
    }
    QCStatus_e ret = m_node->Start();
    if ( ( QC_STATUS_OK == ret ) && m_bHz )
    {
        {
            // The first period starts now: Start() itself can take about a second.
            std::lock_guard<std::mutex> lock( m_rateLock );
            for ( StreamCtx &ctx : m_streams )
            {
                ctx.rate.StartPeriod();
            }
            m_lastRatePrint = std::chrono::steady_clock::now();
            m_bRateRunning = true;
        }
        m_rateThread = std::thread( &SampleRealSense::RateMain, this );
    }

    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "failed to start the RealSense node: %d", ret );
    }
    else if ( m_bInfo )
    {
        // The options as the camera runs with them, as realsense2_camera `ros2 param dump`.
        PrintOptions();
    }

    return ret;
}

void SampleRealSense::OnEvent( const QCNodeEventInfo_t &eventInfo )
{
    QCBufferDescriptorBase_t &bufDesc = eventInfo.frameDesc.GetBuffer( 0 );
    const auto *pInfo =
            dynamic_cast<const RealSenseFrameInfo_t *>( &eventInfo.frameDesc.GetBuffer( 1 ) );
    const auto *pImage = dynamic_cast<const RealSenseImageDescriptor_t *>( &bufDesc );
    const auto *pCloud = dynamic_cast<const PointCloudDescriptor_t *>( &bufDesc );
    const auto *pImu = dynamic_cast<const ImuDescriptor_t *>( &bufDesc );
    const auto *pTf = dynamic_cast<const QRB::Memory::TFMessageDescriptor_t *>( &bufDesc );

    if ( QC_STATUS_OK != eventInfo.status )
    {
        QC_ERROR( "RealSense event error: %d", eventInfo.status );
        printf( "%s: RealSense error event %d (camera disconnected?)\n", m_name.c_str(),
                eventInfo.status );
        return;
    }
    if ( nullptr != pInfo )
    {
        LogFrame( *pInfo );
        if ( ( pInfo->stream > QC_REALSENSE_STREAM_NONE ) &&
             ( pInfo->stream < QC_REALSENSE_STREAM_COUNT ) )
        {
            m_streams[pInfo->stream].lastSampleNs =
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch() )
                            .count();
        }
    }
    if ( nullptr != pImage )
    {
        OnImage( *pImage, pInfo );
    }
    else if ( nullptr != pCloud )
    {
        OnCloud( *pCloud, pInfo );
    }
    else if ( ( nullptr != pImu ) && ( nullptr != pInfo ) )
    {
        OnImu( *pImu, pInfo->stream );
    }
    else if ( ( nullptr != pTf ) && ( nullptr != pInfo ) )
    {
        OnTf( *pTf, pInfo->stream );
    }
    else
    {
        QC_ERROR( "unexpected RealSense event buffer" );
    }
}

void SampleRealSense::LogFrame( const RealSenseFrameInfo_t &info )
{
    if ( nullptr != m_pFrameLog )
    {
        fprintf( m_pFrameLog, "%s,%s,%s,%" PRIu64 ",%" PRIu64 ",%.6f,%d,%s,%" PRIu64 "\n",
                 info.cameraName.CStr(), info.cameraSerial.CStr(),
                 RealSenseStreamName( info.stream ), info.frameNumber, info.timestampNs,
                 info.sensorTimestampMs, static_cast<int>( info.timestampDomain ),
                 info.bHaveMetadataSensorTimestamp
                         ? std::to_string( info.metadataSensorTimestampUs ).c_str()
                         : "",
                 info.hostReceiveNs );
    }
}

void SampleRealSense::OnImage( const RealSenseImageDescriptor_t &image,
                               const RealSenseFrameInfo_t *pInfo )
{
    StreamCtx &ctx = m_streams[image.stream];

    if ( m_bHz )
    {
        OnRate( image.stream );
    }
    if ( m_bEcho )
    {
        EchoImage( image, pInfo );
    }

    if ( ctx.bPub || ctx.bFramesPub )
    {
        /* Everything published points to the same buffer, which goes back to the node when the
         * last subscriber drops what it holds. */
        auto token = std::make_shared<ReleaseToken>(
                m_releaser, static_cast<const BufferDescriptor_t &>( image ) );
        if ( ctx.bPub )
        {
            // The deleter holds the token: the image goes back when the descriptor is dropped.
            DescriptorRef_t descriptor( new RealSenseImageDescriptor_t( image ),
                                        [token]( QCBufferDescriptorBase_t *pDesc ) {
                                            (void) token;
                                            delete pDesc;
                                        } );
            (void) ctx.pub.Publish( descriptor );
        }
        if ( ctx.bFramesPub )
        {
            PublishFrames( ctx.framesPub, image, token );
        }
    }
    else
    {
        RealSenseImageDescriptor_t copy( image );
        m_releaser->Release( copy );
    }
}

void SampleRealSense::OnCloud( const PointCloudDescriptor_t &cloud,
                               const RealSenseFrameInfo_t *pInfo )
{
    StreamCtx &ctx = m_streams[QC_REALSENSE_STREAM_POINTCLOUD];

    if ( m_bHz )
    {
        OnRate( QC_REALSENSE_STREAM_POINTCLOUD );
    }
    if ( m_bEcho )
    {
        EchoCloud( cloud, pInfo );
    }

    if ( ctx.bPub )
    {
        auto token = std::make_shared<ReleaseToken>(
                m_releaser, static_cast<const BufferDescriptor_t &>( cloud ) );
        DescriptorRef_t descriptor( new PointCloudDescriptor_t( cloud ),
                                    [token]( QCBufferDescriptorBase_t *pDesc ) {
                                        (void) token;
                                        delete pDesc;
                                    } );
        (void) ctx.pub.Publish( descriptor );
    }
    else
    {
        PointCloudDescriptor_t copy( cloud );
        m_releaser->Release( copy );
    }
}

void SampleRealSense::PublishFrames( DataPublisher<DataFrames_t> &pub,
                                     const RealSenseImageDescriptor_t &image,
                                     const std::shared_ptr<ReleaseToken> &token )
{
    SharedBuffer_t *pSharedBuffer = new SharedBuffer_t;
    const bool bRgb = ( image.encoding == QC_REALSENSE_ENCODING_RGB8 );
    const bool bBgr = ( image.encoding == QC_REALSENSE_ENCODING_BGR8 );

    if ( bRgb || bBgr )
    {
        // The color image as the QCNode RGB888 / BGR888 image the image samples take, on the
        // same buffer.
        ImageDescriptor_t qcImage;
        qcImage = static_cast<const BufferDescriptor_t &>( image );
        qcImage.format = bRgb ? QC_IMAGE_FORMAT_RGB888 : QC_IMAGE_FORMAT_BGR888;
        qcImage.batchSize = 1;
        qcImage.width = image.width;
        qcImage.height = image.height;
        qcImage.numPlanes = 1;
        qcImage.stride[0] = image.step;
        qcImage.actualHeight[0] = image.height;
        qcImage.planeBufSize[0] = static_cast<uint32_t>( image.GetImageSize() );
        pSharedBuffer->SetBuffer( qcImage );
    }
    else
    {
        // QCNode has no 16-bit or mono image format: the pixels as a plain buffer.
        BufferDescriptor_t buffer;
        buffer = static_cast<const BufferDescriptor_t &>( image );
        pSharedBuffer->SetBuffer( buffer );
    }

    // The deleter holds the token: the image goes back when the frame is dropped.
    std::shared_ptr<SharedBuffer_t> sharedBuffer( pSharedBuffer, [token]( SharedBuffer_t *pBuf ) {
        (void) token;
        delete pBuf;
    } );
    DataFrame_t frame;
    DataFrames_t frames;
    frame.buffer = sharedBuffer;
    frame.frameId = image.frameNumber;
    frame.timestamp = image.timestampNs;
    frames.Add( frame );
    (void) pub.Publish( frames );
}

void SampleRealSense::OnImu( const ImuDescriptor_t &imu, QCRealSenseStream_e stream )
{
    m_imuCount++;
    if ( m_bHz )
    {
        OnRate( stream );
    }
    if ( m_bEcho && ( 1 == ( m_imuCount % kImuEchoEvery ) ) )
    {
        EchoImu( imu, stream );
    }

    if ( nullptr != m_pImuFile )
    {
        fprintf( m_pImuFile,
                 "%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n",
                 m_imuCount, imu.id, imu.timestampNs, imu.angular_velocity.x,
                 imu.angular_velocity.y, imu.angular_velocity.z, imu.linear_acceleration.x,
                 imu.linear_acceleration.y, imu.linear_acceleration.z,
                 RealSenseStreamName( stream ) );
    }

    StreamCtx &ctx = m_streams[stream];
    if ( ctx.bPub )
    {
        // The delivered sample is valid during the callback only: publish a copy.
        DescriptorRef_t descriptor = std::make_shared<ImuDescriptor_t>( imu );
        (void) ctx.pub.Publish( descriptor );
    }
}

void SampleRealSense::OnTf( const QRB::Memory::TFMessageDescriptor_t &tf,
                            QCRealSenseStream_e stream )
{
    if ( m_bHz )
    {
        OnRate( stream );
    }
    if ( m_bEcho )
    {
        EchoTf( tf, stream );
    }

    StreamCtx &ctx = m_streams[stream];
    if ( ctx.bPub && ( nullptr != tf.pBuf ) )
    {
        // The delivered transforms are node memory, valid during the callback only: publish a
        // copy that owns its transforms, freed with the last reference.
        struct TfCopy
        {
            QRB::Memory::TFMessageDescriptor_t desc;
            std::vector<QRB::Memory::TransformStamped_t> storage;
        };
        auto copy = std::make_shared<TfCopy>();
        copy->storage.resize( tf.transformCount );
        if ( tf.transformCount > 0u )
        {
            // memcpy, as the offset of the delivered buffer need not align the array.
            (void) memcpy( copy->storage.data(), tf.GetDataPtr(),
                           tf.transformCount * sizeof( QRB::Memory::TransformStamped_t ) );
        }
        copy->desc = tf;
        copy->desc.pBuf = copy->storage.data();
        copy->desc.size = copy->storage.size() * sizeof( QRB::Memory::TransformStamped_t );
        copy->desc.offset = 0;
        copy->desc.validSize = copy->desc.size;
        copy->desc.allocatorType = QC_MEMORY_ALLOCATOR_HEAP;
        copy->desc.dmaHandle = 0;
        DescriptorRef_t descriptor( copy, &copy->desc );
        (void) ctx.pub.Publish( descriptor );
    }
}

void SampleRealSense::EchoTf( const QRB::Memory::TFMessageDescriptor_t &tf,
                              QCRealSenseStream_e stream )
{
    const uint64_t nsPerSec = 1000000000u;
    const QRB::Memory::TransformStamped_t *pFirst = tf.GetTransformPtr( 0 );
    const uint64_t stamp = ( nullptr != pFirst ) ? pFirst->timestampNs : 0u;

    printf( "%s: %s stamp %" PRIu64 ".%09" PRIu64 " transforms %u\n", m_name.c_str(),
            RealSenseStreamName( stream ), stamp / nsPerSec, stamp % nsPerSec, tf.transformCount );
    // The static transforms once, in full; tf repeats them with a new stamp only.
    if ( QC_REALSENSE_STREAM_TF_STATIC == stream )
    {
        for ( uint32_t i = 0; i < tf.transformCount; i++ )
        {
            QRB::Memory::TransformStamped_t t;
            (void) memcpy( &t, tf.GetTransformPtr( i ), sizeof( t ) );
            const auto &p = t.transform.translation;
            const auto &q = t.transform.rotation;
            printf( "%s:   %s -> %s translation (%.5f, %.5f, %.5f) rotation (%.5f, %.5f, %.5f, "
                    "%.5f)\n",
                    m_name.c_str(), t.frameId.CStr(), t.childFrameId.CStr(), p.x, p.y, p.z, q.x,
                    q.y, q.z, q.w );
        }
    }
    fflush( stdout );
}

void SampleRealSense::EchoImage( const RealSenseImageDescriptor_t &image,
                                 const RealSenseFrameInfo_t *pInfo )
{
    /* Print the center pixel as a quick sanity check of the image content. */
    const uint32_t bpp = RealSenseEncodingBytesPerPixel( image.encoding.CStr() );
    const uint8_t *pCenter =
            image.GetRowPtr( image.height / 2 ) + static_cast<size_t>( image.width / 2 ) * bpp;
    const uint64_t nsPerSec = 1000000000u;
    char value[64];

    if ( 2u == bpp )
    {
        uint16_t pixel = 0;
        (void) memcpy( &pixel, pCenter, sizeof( pixel ) );
        (void) snprintf( value, sizeof( value ), "%u", static_cast<uint32_t>( pixel ) );
    }
    else if ( 1u == bpp )
    {
        (void) snprintf( value, sizeof( value ), "%u", static_cast<uint32_t>( pCenter[0] ) );
    }
    else
    {
        (void) snprintf( value, sizeof( value ), "(%u, %u, %u)",
                         static_cast<uint32_t>( pCenter[0] ), static_cast<uint32_t>( pCenter[1] ),
                         static_cast<uint32_t>( pCenter[2] ) );
    }
    printf( "%s: %s stamp %" PRIu64 ".%09" PRIu64 " frame %" PRIu64 " %s %ux%u %s step %u, "
            "center %s%s\n",
            m_name.c_str(), RealSenseStreamName( image.stream ), image.timestampNs / nsPerSec,
            image.timestampNs % nsPerSec, image.frameNumber, image.frameId.CStr(), image.width,
            image.height, image.encoding.CStr(), image.step, value, MetadataText( pInfo ).c_str() );
}

void SampleRealSense::EchoCloud( const PointCloudDescriptor_t &cloud,
                                 const RealSenseFrameInfo_t *pInfo )
{
    const uint64_t nsPerSec = 1000000000u;
    const uint32_t n = cloud.GetNumPoints();
    float xyz[3] = { 0.0f, 0.0f, 0.0f };

    if ( n > 0u )
    {
        // The middle point, for an ordered cloud the center pixel.
        const uint8_t *pPoint =
                cloud.GetPointPtr( ( cloud.height / 2u ) * cloud.width + cloud.width / 2u );
        (void) memcpy( xyz, pPoint, sizeof( xyz ) );
    }
    printf( "%s: pointcloud stamp %" PRIu64 ".%09" PRIu64 " %s %ux%u points %u step %u%s, middle "
            "point (%.3f, %.3f, %.3f)%s\n",
            m_name.c_str(), cloud.timestampNs / nsPerSec, cloud.timestampNs % nsPerSec,
            cloud.frameId.CStr(), cloud.width, cloud.height, n, cloud.pointStep,
            ( cloud.numFields > 3u ) ? " xyzrgb" : " xyz", static_cast<double>( xyz[0] ),
            static_cast<double>( xyz[1] ), static_cast<double>( xyz[2] ),
            MetadataText( pInfo ).c_str() );
}

void SampleRealSense::EchoImu( const ImuDescriptor_t &imu, QCRealSenseStream_e stream )
{
    const uint64_t nsPerSec = 1000000000u;
    printf( "%s: %s stamp %" PRIu64 ".%09" PRIu64 " %s angular_velocity (%.4f, %.4f, %.4f) "
            "linear_acceleration (%.4f, %.4f, %.4f), sample %" PRIu64 "\n",
            m_name.c_str(), RealSenseStreamName( stream ), imu.timestampNs / nsPerSec,
            imu.timestampNs % nsPerSec, imu.frameId.CStr(), imu.angular_velocity.x,
            imu.angular_velocity.y, imu.angular_velocity.z, imu.linear_acceleration.x,
            imu.linear_acceleration.y, imu.linear_acceleration.z, m_imuCount );
}

void SampleRealSense::IntervalStats::Reset()
{
    count = 0;
    sum = 0.0;
    sumSq = 0.0;
    min = 0.0;
    max = 0.0;
}

void SampleRealSense::IntervalStats::Add( double dt )
{
    min = ( 0 == count ) ? dt : std::min( min, dt );
    max = ( 0 == count ) ? dt : std::max( max, dt );
    sum += dt;
    sumSq += dt * dt;
    count++;
}

void SampleRealSense::IntervalStats::PrintFields() const
{
    const double mean = ( count > 0u ) ? sum / static_cast<double>( count ) : 0.0;
    const double variance =
            ( count > 0u ) ? std::max( 0.0, sumSq / static_cast<double>( count ) - mean * mean )
                           : 0.0;
    printf( "average rate: %.3f\tmin: %.3fs max: %.3fs std dev: %.5fs window: %" PRIu64,
            ( mean > 0.0 ) ? 1.0 / mean : 0.0, min, max, std::sqrt( variance ), count );
}

void SampleRealSense::RateStats::Reset()
{
    bHaveLast = false;
    total.Reset();
    StartPeriod();
}

void SampleRealSense::RateStats::StartPeriod()
{
    period.Reset();
    periodSamples = 0;
}

void SampleRealSense::RateStats::Add( std::chrono::steady_clock::time_point now )
{
    if ( bHaveLast )
    {
        // An interval belongs to the period in which it ends.
        const double dt = std::chrono::duration<double>( now - last ).count();
        total.Add( dt );
        period.Add( dt );
    }
    last = now;
    bHaveLast = true;
    periodSamples++;
}

void SampleRealSense::RateStats::Print( const std::string &sampleName ) const
{
    if ( total.count > 0 )
    {
        printf( "%s: %-16s ", sampleName.c_str(), label.c_str() );
        total.PrintFields();
        printf( "\tsince Start\n" );
    }
}

void SampleRealSense::RateStats::PrintLive( const std::string &sampleName,
                                            std::chrono::steady_clock::time_point now,
                                            double periodSec, double configuredSec )
{
    const double current =
            ( periodSec > 0.0 ) ? static_cast<double>( periodSamples ) / periodSec : 0.0;
    if ( false == bHaveLast )
    {
        printf( "%s: %-16s no sample yet\n", sampleName.c_str(), label.c_str() );
    }
    else if ( 0u == periodSamples )
    {
        // As `ros2 topic hz` "no new messages": the stream stopped.
        printf( "%s: %-16s no new samples for %.1fs\tlast %gs: 0.000\n", sampleName.c_str(),
                label.c_str(), std::chrono::duration<double>( now - last ).count(), configuredSec );
    }
    else if ( 0u == period.count )
    {
        // Samples in the period but no interval ending in it: only the first sample.
        printf( "%s: %-16s first sample\tlast %gs: %.3f\n", sampleName.c_str(), label.c_str(),
                configuredSec, current );
    }
    else
    {
        printf( "%s: %-16s ", sampleName.c_str(), label.c_str() );
        period.PrintFields();
        printf( "\tlast %gs: %.3f\n", configuredSec, current );
    }
    StartPeriod();
}

void SampleRealSense::OnRate( QCRealSenseStream_e stream )
{
    std::lock_guard<std::mutex> lock( m_rateLock );
    m_streams[stream].rate.Add( std::chrono::steady_clock::now() );
}

void SampleRealSense::RateMain()
{
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>( m_hzPeriod ) );
    std::unique_lock<std::mutex> lock( m_rateLock );
    auto next = m_lastRatePrint + period;

    while ( m_bRateRunning )
    {
        if ( m_rateCv.wait_until( lock, next, [this]() { return false == m_bRateRunning; } ) )
        {
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        const double periodSec = std::chrono::duration<double>( now - m_lastRatePrint ).count();
        for ( int s = QC_REALSENSE_STREAM_COLOR; s < QC_REALSENSE_STREAM_COUNT; s++ )
        {
            // tf_static comes once per Start: no rate to print.
            if ( m_streams[s].bEnabled && ( QC_REALSENSE_STREAM_TF_STATIC != s ) )
            {
                m_streams[s].rate.PrintLive( m_name, now, periodSec, m_hzPeriod );
            }
        }
        fflush( stdout );
        m_lastRatePrint = now;
        next += period;
        if ( next < now )
        {
            next = now + period;
        }
    }
}

void SampleRealSense::StopRateThread()
{
    if ( m_rateThread.joinable() )
    {
        {
            std::lock_guard<std::mutex> lock( m_rateLock );
            m_bRateRunning = false;
        }
        m_rateCv.notify_all();
        m_rateThread.join();
    }
}

void SampleRealSense::PrintRates()
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock( m_rateLock );
    for ( const StreamCtx &ctx : m_streams )
    {
        if ( ctx.bEnabled )
        {
            ctx.rate.Print( m_name );
            // A stream that stopped before Stop: its average is that of the time it streamed.
            const double idle =
                    ctx.rate.bHaveLast
                            ? std::chrono::duration<double>( now - ctx.rate.last ).count()
                            : 0.0;
            if ( ( ctx.rate.total.count > 0u ) && ( idle > 1.5 ) )
            {
                printf( "%s: %-16s last sample %.1fs before Stop\n", m_name.c_str(),
                        ctx.rate.label.c_str(), idle );
            }
        }
    }
    fflush( stdout );
}

QCStatus_e SampleRealSense::Stop()
{
    const int64_t stopNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch() )
                                   .count();
    StopRateThread();

    QCStatus_e ret = m_node->Stop();

    // Drop the descriptors still queued for the subscribers, giving their buffers back.
    for ( StreamCtx &ctx : m_streams )
    {
        ctx.pub.Clear();
        ctx.framesPub.Clear();
    }
    // The node is stopped: no callback writes any more.
    for ( FILE *pFile : { m_pImuFile, m_pFrameLog } )
    {
        if ( nullptr != pFile )
        {
            fflush( pFile );
        }
    }

    if ( m_bHz )
    {
        // The node is stopped: no callback updates the rates any more.
        PrintRates();
    }

    if ( QC_STATUS_OK == ret )
    {
        RealSenseMonitor_t monitor{};
        uint32_t size = sizeof( monitor );
        if ( QC_STATUS_OK == m_node->GetMonitoringIfs().Place( &monitor, size ) )
        {
            for ( int s = QC_REALSENSE_STREAM_COLOR; s < QC_REALSENSE_STREAM_COUNT; s++ )
            {
                if ( m_streams[s].bEnabled )
                {
                    // fps is the rate of the last 1 s window of the node: say when that was, so
                    // that a stream that stopped (camera unplugged, ...) is not read as running.
                    const int64_t lastNs = m_streams[s].lastSampleNs.load();
                    const double idle =
                            ( lastNs > 0 ) ? static_cast<double>( stopNs - lastNs ) / 1e9 : 0.0;
                    char when[64];
                    if ( 0 == lastNs )
                    {
                        (void) snprintf( when, sizeof( when ), "no sample" );
                    }
                    else if ( idle > 1.5 )
                    {
                        (void) snprintf( when, sizeof( when ),
                                         "last 1s stream, ended %.1fs before Stop", idle );
                    }
                    else
                    {
                        (void) snprintf( when, sizeof( when ), "last 1s stream" );
                    }
                    printf( "%s: %s %" PRIu64 " (dropped %" PRIu64 ", gaps %" PRIu64
                            ", missed %" PRIu64 ", max consecutive missed %" PRIu64
                            ", fps %.2f (%s))\n",
                            m_name.c_str(),
                            RealSenseStreamName( static_cast<QCRealSenseStream_e>( s ) ),
                            monitor.frameCount[s], monitor.dropCount[s], monitor.gapCount[s],
                            monitor.missedFrames[s], monitor.maxConsecutiveMissed[s],
                            monitor.measuredFps[s], when );
                }
            }
            printf( "%s: connected %s, sync mode %d, timeouts %" PRIu64 ", errors %" PRIu64
                    ", disconnects %" PRIu64 ", release errors %u\n",
                    m_name.c_str(), monitor.bConnected ? "yes" : "no", monitor.interCamSyncMode,
                    monitor.timeoutCount, monitor.errorCount, monitor.disconnectCount,
                    m_releaser->errors.load() );
        }
    }
    else
    {
        QC_ERROR( "failed to stop the RealSense node: %d", ret );
    }

    return ret;
}

QCStatus_e SampleRealSense::Deinit()
{
    StopRateThread();
    // A descriptor dropped from now on no longer gives its buffer back.
    {
        std::lock_guard<std::mutex> guard( m_releaser->lock );
        m_releaser->pNode = nullptr;
    }

    QCStatus_e ret = m_node->DeInitialize();
    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "failed to deinitialize the RealSense node: %d", ret );
    }

    m_node.reset();
    FreeBuffers();
    for ( FILE **ppFile : { &m_pImuFile, &m_pFrameLog } )
    {
        if ( nullptr != *ppFile )
        {
            (void) fclose( *ppFile );
            *ppFile = nullptr;
        }
    }

    return ret;
}

void SampleRealSense::FreeBuffers()
{
    if ( nullptr != m_pBufMgr )
    {
        for ( RealSenseImageDescriptor_t &image : m_images )
        {
            if ( nullptr != image.pBuf )
            {
                (void) m_pBufMgr->Free( image );
            }
        }
        for ( PointCloudDescriptor_t &cloud : m_clouds )
        {
            if ( nullptr != cloud.pBuf )
            {
                (void) m_pBufMgr->Free( cloud );
            }
        }
        BufferManager::Put( m_pBufMgr );
        m_pBufMgr = nullptr;
    }
    m_images.clear();
    m_clouds.clear();
}

REGISTER_SAMPLE( RealSense, SampleRealSense );

}   // namespace sample
}   // namespace QC
