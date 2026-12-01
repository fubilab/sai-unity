#pragma once

#include <spectacularAI/depthai/plugin.hpp>
#include "types.hpp"
#include "mapping.hpp"
#include "output.hpp"
#include "hand_tracker.hpp"
#include "skeleton_tracker.hpp"

#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>

namespace dai {
class DataOutputQueue;
class DataInputQueue;
class ImgFrame;
}

/**
 * Keep the layout in sync with Configuration.cs in the Unity wrapper. New fields must be appended at the end.
 */
struct ConfigurationWrapper {
    bool useStereo=true;
    bool useSlam=false;
    bool useFeatureTracker=true;
    bool fastVio=false;
    bool useColorStereoCameras=false;
    bool useColor=false;
    const char* mapSavePath="";
    const char* mapLoadPath="";
    const char* aprilTagPath="";
    uint32_t accFrequencyHz=500;
    uint32_t gyroFrequencyHz=400;
    int keyframeCandidateEveryNthFrame=6;
    const char* inputResolution="400p";
    const char* recordingFolder="";
    bool recordingOnly=false;
    bool fastImu=false;
    bool lowLatency=false;
    // Hand tracking. Runs the MediaPipe hand models on the same OAK-D as the VIO.
    bool enableHandTracking=false;
    const char* handTrackingPalmModelPath="";
    const char* handTrackingLandmarkModelPath="";
    // Stereo depth is used to calibrate the user's hand size (metric hand position). It needs the IR dot
    // projector (the right camera of the device only sees IR light), see README.
    bool handTrackingUseDepth=true;
    // 0 = projector off, 1 = max
    float handTrackingIrProjectorIntensity=0.0f;
    int handTrackingMaxHands=2;
    // Frame rate of the color camera when hand tracking is enabled, 0 = unchanged (30). The color camera is a main
    // heat source of the device and the networks do not run faster than ~15 Hz. A lower rate also makes them faster.
    int handTrackingColorFps=0;
    // Skeleton tracking (MoveNet SinglePose Lightning, one person) on the same OAK-D. The colour camera settings of the
    // hand tracking (handTrackingColorFps) apply when either tracker is enabled.
    bool enableSkeletonTracking=false;
    const char* skeletonTrackingModelPath="";
};

struct HandTrackingSetup {
    bool enabled = false;
    saiHandTracking::Endpoints endpoints;
    saiHandTracking::Settings settings;
};

struct SkeletonTrackingSetup {
    bool enabled = false;
    saiSkeletonTracking::SkeletonTracker::Endpoints endpoints;
    saiSkeletonTracking::SkeletonTracker::Settings settings;
};

/** The trackers built into the pipeline, and what they share */
struct TrackingSetup {
    HandTrackingSetup hands;
    SkeletonTrackingSetup skeleton;
    // Colour camera intrinsics of the preview frames the trackers see
    saiHandTracking::Intrinsics intrinsics;
    // Colour frames for the trackers (and Unity) and the chip temperature, see FrameDispatcher
    saiTracking::FrameDispatcher::Settings frames;
    std::function<float()> chipTemperature;
    bool any() const { return hands.enabled || skeleton.enabled; }
};

struct PipelineWrapper {
    PipelineWrapper(
        std::shared_ptr<spectacularAI::daiPlugin::Pipeline> handle,
        std::shared_ptr<dai::Pipeline> pipeline,
        std::shared_ptr<dai::Device> device,
        std::shared_ptr<ColorFrameQueue> colorFrames,
        std::shared_ptr<dai::DataOutputQueue> colorOutput,
        TrackingSetup tracking) :
        _handle(handle), _pipeline(pipeline), _device(device),
        _colorFrames(colorFrames), _colorOutput(colorOutput),
        _tracking(std::move(tracking)) {};
    const std::shared_ptr<spectacularAI::daiPlugin::Pipeline> getHandle() const { return _handle; }
    const std::shared_ptr<dai::Device> getDevice() const { return _device; }
    const std::shared_ptr<ColorFrameQueue> getColorFrames() const { return _colorFrames; }
    const std::shared_ptr<dai::DataOutputQueue> getColorOutput() const { return _colorOutput; }
    const TrackingSetup& getTracking() const { return _tracking; }

private:
    const std::shared_ptr<spectacularAI::daiPlugin::Pipeline> _handle;
    const std::shared_ptr<dai::Pipeline> _pipeline;
    const std::shared_ptr<dai::Device> _device;
    const std::shared_ptr<ColorFrameQueue> _colorFrames;
    const std::shared_ptr<dai::DataOutputQueue> _colorOutput;
    const TrackingSetup _tracking;
};

struct SessionWrapper {
    SessionWrapper(
        std::unique_ptr<spectacularAI::daiPlugin::Session> handle,
        std::shared_ptr<ColorFrameQueue> colorFrames,
        std::shared_ptr<dai::DataOutputQueue> colorOutput,
        std::unique_ptr<saiHandTracking::HandTracker> handTracker,
        std::unique_ptr<saiSkeletonTracking::SkeletonTracker> skeletonTracker,
        std::unique_ptr<saiTracking::FrameDispatcher> frameDispatcher,
        const saiHandTracking::Intrinsics& colorIntrinsics) :
        _handle(std::move(handle)), _colorFrames(colorFrames), _colorOutput(colorOutput),
        _colorIntrinsics(colorIntrinsics), _handTracker(std::move(handTracker)),
        _skeletonTracker(std::move(skeletonTracker)), _frameDispatcher(std::move(frameDispatcher)) {
        if (_frameDispatcher) _frameDispatcher->start();
    };
    spectacularAI::daiPlugin::Session* getHandle() const { return _handle.get(); }
    const std::shared_ptr<ColorFrameQueue> getColorFrames() const { return _colorFrames; }
    const std::shared_ptr<dai::DataOutputQueue> getColorOutput() const { return _colorOutput; }
    saiHandTracking::HandTracker* getHandTracker() const { return _handTracker.get(); }
    saiSkeletonTracking::SkeletonTracker* getSkeletonTracker() const { return _skeletonTracker.get(); }
    const saiTracking::FrameDispatcher* getFrameDispatcher() const { return _frameDispatcher.get(); }
    const saiHandTracking::Intrinsics& getColorIntrinsics() const { return _colorIntrinsics; }

private:
    std::unique_ptr<spectacularAI::daiPlugin::Session> _handle;
    const std::shared_ptr<ColorFrameQueue> _colorFrames;
    const std::shared_ptr<dai::DataOutputQueue> _colorOutput;
    // Stop (join) the worker threads before the other members are destroyed. The dispatcher calls into the trackers,
    // so it is declared after them and therefore destroyed (stopped) first.
    const saiHandTracking::Intrinsics _colorIntrinsics;
    std::unique_ptr<saiHandTracking::HandTracker> _handTracker;
    std::unique_ptr<saiSkeletonTracking::SkeletonTracker> _skeletonTracker;
    std::unique_ptr<saiTracking::FrameDispatcher> _frameDispatcher;
};

struct ColorFrameWrapper {
    explicit ColorFrameWrapper(std::shared_ptr<dai::ImgFrame> frame) : _frame(frame) {};
    const std::shared_ptr<dai::ImgFrame> getHandle() const { return _frame; }

private:
    const std::shared_ptr<dai::ImgFrame> _frame;
};

extern "C"
{
    /** Pipeline API */
    EXPORT_API PipelineWrapper* sai_depthai_pipeline_build(
        ConfigurationWrapper* configuration,
        const char** internalParameters,
        int internalParametersCount,
        callback_t_mapper_output onMapperOutput);
    /** Message of the last error of a failed call of this thread. Returns the length of the message. */
    EXPORT_API int sai_depthai_get_last_error(char* buffer, int bufferSize);
    EXPORT_API SessionWrapper* sai_depthai_pipeline_start_session(PipelineWrapper* pipelineHandle, char* errorMsg);
    EXPORT_API void sai_depthai_pipeline_release(PipelineWrapper* pipelineHandle);
    /** Prints device CPU, memory and temperature to the native log (diagnostics) */
    EXPORT_API void sai_depthai_pipeline_print_device_stats(PipelineWrapper* pipelineHandle);

    /** Session API */
    EXPORT_API bool sai_depthai_session_has_output(const SessionWrapper* sessionHandle);
    EXPORT_API VioOutputWrapper* sai_depthai_session_get_output(SessionWrapper* sessionHandle);
    EXPORT_API VioOutputWrapper* sai_depthai_session_wait_for_output(SessionWrapper* sessionHandle);
    EXPORT_API ColorFrameWrapper* sai_depthai_session_get_color_frame(const SessionWrapper* sessionHandle);
    EXPORT_API unsigned int sai_color_frame_get_width(const ColorFrameWrapper* colorFrameHandle);
    EXPORT_API unsigned int sai_color_frame_get_height(const ColorFrameWrapper* colorFrameHandle);
    EXPORT_API int64_t sai_color_frame_get_sequence_number(const ColorFrameWrapper* colorFrameHandle);
    EXPORT_API double sai_color_frame_get_timestamp(const ColorFrameWrapper* colorFrameHandle);
    EXPORT_API const uint8_t* sai_color_frame_get_data(const ColorFrameWrapper* colorFrameHandle);
    EXPORT_API unsigned int sai_color_frame_get_data_size(const ColorFrameWrapper* colorFrameHandle);
    EXPORT_API void sai_color_frame_release(const ColorFrameWrapper* colorFrameHandle);

    /**
     * Hand tracking API. Hand tracking runs on its own thread, these functions never block.
     *
     * sai_depthai_session_get_hand_frame copies the latest hand tracking result when it is newer than
     * afterSequence. Returns the number of hands (>= 0), -1 when there is no newer result and -2 when hand
     * tracking is not enabled. The buffer receives one block of sai_hand_tracking_float_stride() floats per
     * hand. Layout of a block (21 landmarks x 3 floats each):
     *   [0] id  [1] landmark score  [2] handedness (> 0.5 right hand)  [3] gesture  [4] ROI rotation (rad)
     *   [5] hand scale (user's hand size relative to the model)  [6] stereo depth at palm (m, 0 = none)
     *   [7] placed (1 when the camera landmarks are valid)
     *   [8..70]    image landmarks: x, y normalized in the color image, z relative
     *   [71..133]  camera landmarks: meters, camera frame (x right, y down, z forward)
     *   [134..196] hand centered landmarks in meters, image aligned axes
     * deviceTimestamp is in seconds on the same clock as the VIO pose times.
     */
    EXPORT_API int sai_hand_tracking_float_stride();
    EXPORT_API int sai_depthai_session_get_hand_frame(
        const SessionWrapper* sessionHandle,
        int64_t afterSequence,
        int64_t* sequence,
        double* deviceTimestamp,
        double* latencyMs,
        float* buffer,
        int bufferFloats);
    /** Color image size and intrinsics (fx, fy, cx, cy) used for the camera landmarks */
    EXPORT_API bool sai_depthai_session_get_hand_info(
        const SessionWrapper* sessionHandle,
        float* intrinsics,
        int* width,
        int* height);
    /**
     * Health of the hand tracking: chip temperature (Celsius), work reduction level (0 = none, 1..3 = the device is
     * hot and the tracking is slowed down) and whether the networks stopped answering. False without hand tracking.
     */
    EXPORT_API bool sai_depthai_session_get_hand_status(
        const SessionWrapper* sessionHandle,
        float* chipTemperature,
        int* throttleLevel,
        bool* stalled);
    /**
     * Switches the trackers on or off while the session runs, without restarting it. A tracker that is off gets no
     * network inputs and publishes no results; the next "on" starts with a search. A tracker that is not built in
     * (see the Configuration) is ignored.
     */
    EXPORT_API void sai_depthai_session_set_tracking(SessionWrapper* sessionHandle, bool handsOn, bool skeletonOn);

    /**
     * Skeleton tracking API (MoveNet, one person). Runs on its own thread, these functions never block.
     *
     * sai_depthai_session_get_skeleton_frame copies the latest result when it is newer than afterSequence. Returns 1
     * when a result was written, -1 when there is no newer result (or skeleton tracking is switched off) and -2 when
     * skeleton tracking is not built in. Layout of the sai_skeleton_tracking_float_stride() (57) floats:
     *   [0] person found (1/0)  [1] torso score (mean of shoulders and hips)
     *   [2..5] crop the network looked at: x min, y min, x max, y max, normalised to the colour image
     *   [6..56] 17 joints (MoveNet order, the person's own left/right) x (x, y normalised to the colour image, score)
     */
    EXPORT_API int sai_skeleton_tracking_float_stride();
    EXPORT_API int sai_depthai_session_get_skeleton_frame(
        const SessionWrapper* sessionHandle,
        int64_t afterSequence,
        int64_t* sequence,
        double* deviceTimestamp,
        double* latencyMs,
        float* buffer,
        int bufferFloats);
    /** Whether the skeleton network stopped answering. False when skeleton tracking is not built in. */
    EXPORT_API bool sai_depthai_session_get_skeleton_status(const SessionWrapper* sessionHandle, bool* stalled);
    /** Colour image size and intrinsics (fx, fy, cx, cy) of the frames the trackers see; false without trackers */
    EXPORT_API bool sai_depthai_session_get_color_info(
        const SessionWrapper* sessionHandle,
        float* intrinsics,
        int* width,
        int* height);
    /** True when an offline replay (SAI_HAND_REPLAY) has processed all frames */
    EXPORT_API bool sai_depthai_session_hand_replay_finished(const SessionWrapper* sessionHandle);

    EXPORT_API void sai_depthai_session_add_trigger(
        SessionWrapper* sessionHandle,
        double t,
        int tag);
    EXPORT_API void sai_depthai_session_add_absolute_pose(
        SessionWrapper* sessionHandle,
        spectacularAI::Pose pose,
        Matrix3dWrapper positionCovariance,
        double orientationVariance);
    EXPORT_API spectacularAI::CameraPose* sai_depthai_session_get_rgb_camera_pose(
        SessionWrapper* sessionHandle,
        const VioOutputWrapper* vioOutputHandle);
    EXPORT_API void sai_depthai_session_release(SessionWrapper* sessionHandle);
}
