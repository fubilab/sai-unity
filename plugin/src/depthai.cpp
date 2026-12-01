#include "../include/spectacularAI/unity/depthai.hpp"

#include <string>
#include <depthai/depthai.hpp>
#include <depthai/device/DataQueue.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/pipeline/datatype/Buffer.hpp>
#include <depthai/pipeline/node/StereoDepth.hpp>
#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {

bool envEnabled(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr && value[0] != '\0' && std::strcmp(value, "0") != 0;
}

int envInt(const char* name, int defaultValue) {
    const char* value = std::getenv(name);
    return (value != nullptr && value[0] != '\0') ? std::atoi(value) : defaultValue;
}

std::string envString(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr ? std::string(value) : std::string();
}

void create_configuration(
        const ConfigurationWrapper &w,
        const char** internalParameters,
        int internalParametersCount,
        spectacularAI::daiPlugin::Configuration &config) {
    config.useStereo = w.useStereo;
    config.useSlam = w.useSlam;
    config.useFeatureTracker = w.useFeatureTracker;
    config.fastVio = w.fastVio;
    config.useColorStereoCameras = w.useColorStereoCameras;
    config.mapSavePath = w.mapSavePath;
    config.mapLoadPath = w.mapLoadPath;
    config.aprilTagPath = w.aprilTagPath;
    config.accFrequencyHz = w.accFrequencyHz;
    config.gyroFrequencyHz = w.gyroFrequencyHz;
    config.keyframeCandidateEveryNthFrame = w.keyframeCandidateEveryNthFrame;
    config.inputResolution = w.inputResolution;
    config.recordingFolder = w.recordingFolder;
    config.recordingOnly = w.recordingOnly;
    config.fastImu = w.fastImu;
    config.lowLatency = w.lowLatency;
    // The hand tracking needs the color camera
    config.useColor = w.useColor || w.enableHandTracking;

    for (int i = 0; i < internalParametersCount; ++i) {
        std::string k = std::string(internalParameters[2 * i]);
        std::string v = std::string(internalParameters[2 * i + 1]);
        config.internalParameters.insert(std::make_pair(k, v));
    }
}

// Error of the last failed call of this thread, see sai_depthai_get_last_error
thread_local std::string g_lastError;

void copyError(char* errorMsg, const char* message) {
    g_lastError = message;
    if (errorMsg == nullptr) return;
    strncpy(errorMsg, message, 1000 - 1);
    errorMsg[1000 - 1] = '\0';
}

// Intrinsics of the color preview image, from the device calibration
saiHandTracking::Intrinsics readColorIntrinsics(dai::Device& device, int width, int height) {
    saiHandTracking::Intrinsics intrinsics;
    try {
        const auto matrix = device.readCalibration().getCameraIntrinsics(dai::CameraBoardSocket::CAM_A, width, height);
        intrinsics.fx = matrix[0][0];
        intrinsics.fy = matrix[1][1];
        intrinsics.cx = matrix[0][2];
        intrinsics.cy = matrix[1][2];
    } catch (const std::exception& e) {
        std::cerr << "[sai-hand] cannot read color camera calibration: " << e.what() << std::endl;
    }
    return intrinsics;
}

} // anonymous namespace

PipelineWrapper* sai_depthai_pipeline_build(
        ConfigurationWrapper* configuration,
        const char** internalParameters,
        int internalParametersCount,
        callback_t_mapper_output onMapperOutput) {
    // Same signature as the original plugin, errors are reported with sai_depthai_get_last_error
    char* errorMsg = nullptr;
    g_lastError.clear();
    try {
        std::shared_ptr<dai::Pipeline> pipeline = std::make_shared<dai::Pipeline>();
        std::shared_ptr<ColorFrameQueue> colorFrames = std::make_shared<ColorFrameQueue>();

        spectacularAI::daiPlugin::Configuration config;
        create_configuration(*configuration, internalParameters, internalParametersCount, config);

        std::shared_ptr<spectacularAI::daiPlugin::Pipeline> handle = onMapperOutput ?
            std::make_shared<spectacularAI::daiPlugin::Pipeline>(*pipeline, config,
                [onMapperOutput](spectacularAI::mapping::MapperOutputPtr mapperOutput) {
                    onMapperOutput(new MapperOutputWrapper(mapperOutput));
                })
            : std::make_shared<spectacularAI::daiPlugin::Pipeline>(*pipeline, config);

        const bool handTrackingRequested = configuration->enableHandTracking;
        const bool skeletonTrackingEnabled = configuration->enableSkeletonTracking;
        const bool trackingRequested = handTrackingRequested || skeletonTrackingEnabled;
        const bool wantColor = configuration->useColor || trackingRequested;
        int previewWidth = 0;
        int previewHeight = 0;
        if (wantColor) {
            if (!handle->color) throw std::runtime_error("The color camera is not available in this configuration.");
            handle->color->setInterleaved(false);
            // The color camera is a main heat source of the device. Hand tracking does not need 30 fps.
            const int colorFps = envInt("SAI_HAND_COLOR_FPS", configuration->handTrackingColorFps);
            if (trackingRequested && colorFps > 0) handle->color->setFps(static_cast<float>(colorFps));
            // Experiment: bias the auto exposure (-9..9), e.g. darker when the projector lights the hands
            if (const char* compensation = std::getenv("SAI_HAND_AE_COMPENSATION")) {
                handle->color->initialControl.setAutoExposureCompensation(std::atoi(compensation));
            }
            previewWidth = handle->color->getPreviewWidth();
            previewHeight = handle->color->getPreviewHeight();
            if (envEnabled("SAI_HAND_TRACKING_DEBUG")) {
                std::clog << "[sai-hand] color camera: fps=" << handle->color->getFps()
                    << " preview=" << previewWidth << "x" << previewHeight
                    << " isp=" << handle->color->getIspWidth() << "x" << handle->color->getIspHeight() << std::endl;
            }

            // In offline replay nobody reads the live preview. Do not stream it (diagnostics, SAI_HAND_NO_PREVIEW).
            if (!envEnabled("SAI_HAND_NO_PREVIEW")) {
                auto colorOutputNode = pipeline->create<dai::node::XLinkOut>();
                colorOutputNode->setStreamName("sai_color");
                colorOutputNode->input.setBlocking(false);
                colorOutputNode->input.setQueueSize(1);
                handle->color->preview.link(colorOutputNode->input);
            }
        }

        const bool handTrackingEnabled = handTrackingRequested;
        if (handTrackingEnabled &&
            (configuration->handTrackingPalmModelPath == nullptr || configuration->handTrackingPalmModelPath[0] == '\0' ||
             configuration->handTrackingLandmarkModelPath == nullptr || configuration->handTrackingLandmarkModelPath[0] == '\0')) {
            throw std::runtime_error("Hand tracking requires the palm detection and hand landmark model paths.");
        }
        if (skeletonTrackingEnabled &&
            (configuration->skeletonTrackingModelPath == nullptr || configuration->skeletonTrackingModelPath[0] == '\0')) {
            throw std::runtime_error("Skeleton tracking requires the skeleton model path.");
        }

        bool depthEnabled = false;
        if (handTrackingEnabled) {
            // Palm detection: host sends the (letterboxed) color frame, receives the raw detections
            auto palmInput = pipeline->create<dai::node::XLinkIn>();
            palmInput->setStreamName("sai_hand_palm_input");
            if (envInt("SAI_HAND_XLINKIN_FRAMES", 0) > 0) palmInput->setNumFrames(envInt("SAI_HAND_XLINKIN_FRAMES", 0));
            if (envInt("SAI_HAND_XLINKIN_MAXSIZE", 0) > 0) palmInput->setMaxDataSize(envInt("SAI_HAND_XLINKIN_MAXSIZE", 0));
            auto palmNetwork = pipeline->create<dai::node::NeuralNetwork>();
            palmNetwork->setBlobPath(configuration->handTrackingPalmModelPath);
            palmNetwork->setNumInferenceThreads(envInt("SAI_HAND_PALM_THREADS", 1));
            if (envInt("SAI_HAND_PALM_NCE", 0) > 0) palmNetwork->setNumNCEPerInferenceThread(envInt("SAI_HAND_PALM_NCE", 0));
            // Experiment: the output message pool of the network (depthai default 8). A network blocks when all its
            // output messages are still held downstream.
            if (envInt("SAI_HAND_PALM_POOL_FRAMES", 0) > 0) palmNetwork->setNumPoolFrames(envInt("SAI_HAND_PALM_POOL_FRAMES", 0));
            palmInput->out.link(palmNetwork->input);
            if (envEnabled("SAI_HAND_PALM_ECHO")) {
                // Diagnostics: a copy of every palm input as it leaves the XLinkIn node. At a stall it tells whether
                // the inputs still arrive on the device (then the network or its input queue is stuck) or not.
                // Non-blocking, so that it never holds the XLinkIn node up.
                auto palmEcho = pipeline->create<dai::node::XLinkOut>();
                palmEcho->setStreamName("sai_hand_palm_echo");
                palmEcho->input.setBlocking(false);
                palmEcho->input.setQueueSize(4);
                palmInput->out.link(palmEcho->input);
            }
            auto palmOutput = pipeline->create<dai::node::XLinkOut>();
            palmOutput->setStreamName("sai_hand_palm");
            if (envEnabled("SAI_HAND_NN_OUT_NONBLOCKING")) {
                palmOutput->input.setBlocking(false);
                palmOutput->input.setQueueSize(4);
            }
            palmNetwork->out.link(palmOutput->input);
            if (envEnabled("SAI_HAND_PALM_PASSTHROUGH")) {
                auto palmPassthrough = pipeline->create<dai::node::XLinkOut>();
                palmPassthrough->setStreamName("sai_hand_palm_pass");
                palmPassthrough->input.setBlocking(false);
                palmPassthrough->input.setQueueSize(4);
                palmNetwork->passthrough.link(palmPassthrough->input);
            }

            // Hand landmarks: host sends the cropped and rotated hand image(s)
            auto landmarkInput = pipeline->create<dai::node::XLinkIn>();
            landmarkInput->setStreamName("sai_hand_landmark_input");
            if (envInt("SAI_HAND_XLINKIN_FRAMES", 0) > 0) landmarkInput->setNumFrames(envInt("SAI_HAND_XLINKIN_FRAMES", 0));
            if (envInt("SAI_HAND_XLINKIN_MAXSIZE", 0) > 0) landmarkInput->setMaxDataSize(envInt("SAI_HAND_XLINKIN_MAXSIZE", 0));
            auto landmarkNetwork = pipeline->create<dai::node::NeuralNetwork>();
            landmarkNetwork->setBlobPath(configuration->handTrackingLandmarkModelPath);
            // One thread: palm (1 x 4 shaves) + landmark (1 x 4 shaves) fit the 8 shaves the device gives the networks
            // next to the VIO nodes. With 2 landmark threads the palm network stopped answering much more often
            // (stress test on the ARML: 7/10 runs vs 2/8, see README).
            landmarkNetwork->setNumInferenceThreads(envInt("SAI_HAND_LM_THREADS", 1));
            if (envInt("SAI_HAND_LM_NCE", 0) > 0) landmarkNetwork->setNumNCEPerInferenceThread(envInt("SAI_HAND_LM_NCE", 0));
            landmarkInput->out.link(landmarkNetwork->input);
            auto landmarkOutput = pipeline->create<dai::node::XLinkOut>();
            landmarkOutput->setStreamName("sai_hand_landmark");
            landmarkNetwork->out.link(landmarkOutput->input);

            // Depth aligned to the color camera, used to calibrate the user's hand size
            depthEnabled = configuration->handTrackingUseDepth && configuration->useStereo &&
                !configuration->useColorStereoCameras;
            if (depthEnabled && (!handle->monoLeft || !handle->monoRight)) {
                std::cerr << "[sai-hand] stereo cameras not available, hand depth disabled" << std::endl;
                depthEnabled = false;
            }
            if (depthEnabled) {
                auto stereo = pipeline->create<dai::node::StereoDepth>();
                stereo->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::HIGH_DENSITY);
                stereo->setDepthAlign(dai::CameraBoardSocket::CAM_A);
                stereo->setLeftRightCheck(true);
                stereo->setOutputSize(previewWidth, previewHeight);
                handle->monoLeft->out.link(stereo->left);
                handle->monoRight->out.link(stereo->right);
                auto depthOutput = pipeline->create<dai::node::XLinkOut>();
                depthOutput->setStreamName("sai_hand_depth");
                depthOutput->input.setBlocking(false);
                depthOutput->input.setQueueSize(2);
                stereo->depth.link(depthOutput->input);
            }
        }

        if (skeletonTrackingEnabled) {
            // Skeleton (MoveNet): host sends the 192 x 192 crop around the person, receives the 17 joints
            auto skeletonInput = pipeline->create<dai::node::XLinkIn>();
            skeletonInput->setStreamName("sai_skeleton_input");
            auto skeletonNetwork = pipeline->create<dai::node::NeuralNetwork>();
            skeletonNetwork->setBlobPath(configuration->skeletonTrackingModelPath);
            skeletonNetwork->setNumInferenceThreads(1);
            skeletonInput->out.link(skeletonNetwork->input);
            auto skeletonOutput = pipeline->create<dai::node::XLinkOut>();
            skeletonOutput->setStreamName("sai_skeleton");
            skeletonNetwork->out.link(skeletonOutput->input);
        }

        // Diagnostics: stream the left mono camera (the VIO input) to log its exposure, ISO and brightness
        if (envEnabled("SAI_DEBUG_MONO") && handle->monoLeft) {
            auto monoDebug = pipeline->create<dai::node::XLinkOut>();
            monoDebug->setStreamName("sai_debug_mono");
            monoDebug->input.setBlocking(false);
            monoDebug->input.setQueueSize(1);
            handle->monoLeft->out.link(monoDebug->input);
        }

        if (envEnabled("SAI_HAND_BENCH")) {
            auto benchIn = pipeline->create<dai::node::XLinkIn>();
            benchIn->setStreamName("sai_bench_in");
            auto benchOut = pipeline->create<dai::node::XLinkOut>();
            benchOut->setStreamName("sai_bench_out");
            benchIn->out.link(benchOut->input);
        }

        if (envEnabled("SAI_HAND_DUMP_NODES")) {
            const auto schema = pipeline->getPipelineSchema(dai::SerializationType::JSON);
            for (const auto& entry : schema.nodes) {
                const auto& node = entry.second;
                std::string properties(node.properties.begin(), node.properties.end());
                if (properties.size() > 1500) properties.resize(1500);
                std::clog << "[sai-hand] node " << node.id << " " << node.name << " " << properties << std::endl;
            }
        }

        if (envEnabled("SAI_HAND_TRACKING_DEBUG")) {
            std::clog << "[sai-hand] pipeline nodes:";
            for (const auto& node : pipeline->getAllNodes()) std::clog << " " << node->getName();
            std::clog << std::endl;
        }

        std::shared_ptr<dai::Device> device = std::make_shared<dai::Device>(*pipeline);
        // Diagnostics: more of the device firmware log (trace, debug, info; default warn)
        if (const char* level = std::getenv("SAI_DEVICE_LOG_LEVEL")) {
            const std::string name(level);
            const dai::LogLevel logLevel = name == "trace" ? dai::LogLevel::TRACE
                : name == "debug" ? dai::LogLevel::DEBUG
                : name == "info" ? dai::LogLevel::INFO : dai::LogLevel::WARN;
            device->setLogLevel(logLevel);
            device->setLogOutputLevel(logLevel);
        }
        if (envEnabled("SAI_DEBUG_MONO") && handle->monoLeft) {
            auto monoQueue = device->getOutputQueue("sai_debug_mono", 1, false);
            auto lastPrint = std::make_shared<std::chrono::steady_clock::time_point>(std::chrono::steady_clock::now());
            monoQueue->addCallback([lastPrint](std::shared_ptr<dai::ADatatype> message) {
                auto frame = std::dynamic_pointer_cast<dai::ImgFrame>(message);
                const auto now = std::chrono::steady_clock::now();
                if (!frame || now - *lastPrint < std::chrono::seconds(2)) return;
                *lastPrint = now;
                const std::vector<std::uint8_t>& data = frame->getData();
                double sum = 0.0;
                std::size_t count = 0;
                for (std::size_t i = 0; i < data.size(); i += 16, ++count) sum += data[i];
                std::clog << "[sai-debug] mono left: " << frame->getWidth() << "x" << frame->getHeight()
                    << " exposure " << frame->getExposureTime().count() << " us iso " << frame->getSensitivity()
                    << " mean " << (count ? sum / count : 0.0) << std::endl;
            });
        }
        std::shared_ptr<dai::DataOutputQueue> colorOutput =
            (wantColor && !envEnabled("SAI_HAND_NO_PREVIEW")) ? device->getOutputQueue("sai_color", 1, false) : nullptr;

        TrackingSetup tracking;
        if (trackingRequested) {
            tracking.intrinsics = readColorIntrinsics(*device, previewWidth, previewHeight);
            std::shared_ptr<dai::Device> deviceForTemperature = device;
            tracking.chipTemperature = [deviceForTemperature]() {
                return deviceForTemperature->getChipTemperature().average;
            };
            tracking.frames.throttleStartC = static_cast<float>(
                envInt("SAI_HAND_THROTTLE_START_C", static_cast<int>(tracking.frames.throttleStartC)));
            // Testing and diagnostics, see README
            tracking.frames.replayPath = envString("SAI_HAND_REPLAY");
            tracking.frames.replayRealtime = envEnabled("SAI_HAND_REPLAY_REALTIME");
            tracking.frames.replayLoop = envEnabled("SAI_HAND_REPLAY_LOOP");
        }
        if (skeletonTrackingEnabled) {
            SkeletonTrackingSetup& skeleton = tracking.skeleton;
            skeleton.enabled = true;
            skeleton.endpoints.input = device->getInputQueue("sai_skeleton_input", 4, false);
            skeleton.endpoints.output = device->getOutputQueue("sai_skeleton", 4, false);
            skeleton.settings.logPath = envString("SAI_SKELETON_LOG");
            skeleton.settings.inputBgr = envInt("SAI_SKELETON_BGR", skeleton.settings.inputBgr ? 1 : 0) != 0;
            skeleton.settings.pacing = tracking.frames.replayPath.empty();
            skeleton.settings.networkTimeoutMs =
                std::max(100, envInt("SAI_SKELETON_NN_TIMEOUT_MS", skeleton.settings.networkTimeoutMs));
        }
        HandTrackingSetup& handTracking = tracking.hands;
        if (handTrackingEnabled) {
            if (depthEnabled && configuration->handTrackingIrProjectorIntensity > 0.0f) {
                if (!device->setIrLaserDotProjectorIntensity(configuration->handTrackingIrProjectorIntensity)) {
                    std::cerr << "[sai-hand] cannot enable the IR dot projector" << std::endl;
                }
            }
            handTracking.enabled = true;
            handTracking.endpoints.palmInput = device->getInputQueue("sai_hand_palm_input", 4, false);
            handTracking.endpoints.palmOutput = device->getOutputQueue("sai_hand_palm", 4, false);
            handTracking.endpoints.landmarkInput = device->getInputQueue("sai_hand_landmark_input", 4, false);
            handTracking.endpoints.landmarkOutput = device->getOutputQueue("sai_hand_landmark", 4, false);
            if (envEnabled("SAI_HAND_PALM_PASSTHROUGH")) {
                handTracking.endpoints.palmPassthrough = device->getOutputQueue("sai_hand_palm_pass", 4, false);
            }
            if (envEnabled("SAI_HAND_PALM_ECHO")) {
                handTracking.endpoints.palmEcho = device->getOutputQueue("sai_hand_palm_echo", 8, false);
            }
            {
                std::shared_ptr<dai::Device> deviceForStats = device;
                handTracking.endpoints.deviceStats = [deviceForStats]() {
                    const auto css = deviceForStats->getLeonCssCpuUsage();
                    const auto mss = deviceForStats->getLeonMssCpuUsage();
                    const auto ddr = deviceForStats->getDdrMemoryUsage();
                    const auto cmx = deviceForStats->getCmxMemoryUsage();
                    const auto css_heap = deviceForStats->getLeonCssHeapUsage();
                    const auto mss_heap = deviceForStats->getLeonMssHeapUsage();
                    std::ostringstream line;
                    line << std::fixed << std::setprecision(1) << "leonCSS " << css.average * 100.0f << "% leonMSS "
                        << mss.average * 100.0f << "% ddr " << ddr.used / 1024 << "/" << ddr.total / 1024 << " kB cmx "
                        << cmx.used / 1024 << "/" << cmx.total / 1024 << " kB heap css " << css_heap.used / 1024 << "/"
                        << css_heap.total / 1024 << " kB mss " << mss_heap.used / 1024 << "/" << mss_heap.total / 1024
                        << " kB temp " << deviceForStats->getChipTemperature().average << " C";
                    return line.str();
                };
            }
            if (depthEnabled) handTracking.endpoints.depth = device->getOutputQueue("sai_hand_depth", 2, false);
            handTracking.settings.searchIntervalMs =
                envInt("SAI_HAND_SEARCH_INTERVAL_MS", handTracking.settings.searchIntervalMs);
            handTracking.settings.searchCrops = envInt("SAI_HAND_SEARCH_CROPS", 1) != 0;
            handTracking.settings.networkTimeoutMs = std::max(100, envInt("SAI_HAND_NN_TIMEOUT_MS", handTracking.settings.networkTimeoutMs));
            handTracking.settings.stallTimeouts = std::max(1, envInt("SAI_HAND_STALL_TIMEOUTS", handTracking.settings.stallTimeouts));
            handTracking.settings.rejectionMemoryMs = envInt("SAI_HAND_REJECT_MEMORY_MS", handTracking.settings.rejectionMemoryMs);
            handTracking.settings.recoveryMs = envInt("SAI_HAND_RECOVERY_MS", handTracking.settings.recoveryMs);
            if (const char* threshold = std::getenv("SAI_HAND_PALM_THRESHOLD")) {
                // percent, for experiments: a lower threshold gives more candidates
                handTracking.settings.palmScoreThreshold = std::max(0.05f, std::min(0.95f, static_cast<float>(std::atoi(threshold)) / 100.0f));
            }
            handTracking.settings.maxHands = std::max(1, std::min(2, configuration->handTrackingMaxHands));
            handTracking.settings.solo = handTracking.settings.maxHands == 1;
            handTracking.settings.pacing = tracking.frames.replayPath.empty();
            handTracking.settings.logPath = envString("SAI_HAND_LOG");
            if (envEnabled("SAI_HAND_TRACKING_DEBUG")) {
                std::clog << "[sai-hand] color intrinsics fx=" << tracking.intrinsics.fx
                    << " fy=" << tracking.intrinsics.fy << " cx=" << tracking.intrinsics.cx
                    << " cy=" << tracking.intrinsics.cy << " depth=" << (depthEnabled ? "on" : "off") << std::endl;
            }
        }

        return new PipelineWrapper(handle, pipeline, device, colorFrames, colorOutput, std::move(tracking));
    } catch (const std::exception &e) {
        copyError(errorMsg, e.what());
    } catch (...) {
        copyError(errorMsg, "Unknown native exception while building the DepthAI pipeline.");
    }

    return nullptr;
}

SessionWrapper* sai_depthai_pipeline_start_session(PipelineWrapper* pipelineHandle, char* errorMsg) {
    if (pipelineHandle == nullptr) {
        copyError(errorMsg, "The pipeline was not created.");
        return nullptr;
    }
    g_lastError.clear();
    try {
        std::unique_ptr<spectacularAI::daiPlugin::Session> session =
            pipelineHandle->getHandle()->startSession(*pipelineHandle->getDevice());

        if (envEnabled("SAI_HAND_BENCH")) {
            // Host -> device -> host round trip time for different message sizes under the real pipeline load
            dai::Device& device = *pipelineHandle->getDevice();
            auto input = device.getInputQueue("sai_bench_in", 4, false);
            auto output = device.getOutputQueue("sai_bench_out", 4, false);
            for (std::size_t size : {1024u, 49152u, 150528u, 300000u}) {
                std::vector<double> times;
                for (int i = 0; i < 60; ++i) {
                    auto message = std::make_shared<dai::Buffer>();
                    message->setData(std::vector<std::uint8_t>(size, 1));
                    const auto start = std::chrono::steady_clock::now();
                    input->send(message);
                    bool timedOut = false;
                    output->get<dai::Buffer>(std::chrono::milliseconds(2000), timedOut);
                    if (timedOut) break;
                    times.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
                }
                if (times.size() > 10) {
                    std::sort(times.begin(), times.end());
                    std::clog << "[sai-hand] bench loopback " << size << " bytes: median " << times[times.size() / 2]
                        << " ms, p90 " << times[times.size() * 9 / 10] << " ms, max " << times.back() << " ms" << std::endl;
                }
            }
        }

        std::unique_ptr<saiHandTracking::HandTracker> handTracker;
        std::unique_ptr<saiSkeletonTracking::SkeletonTracker> skeletonTracker;
        std::unique_ptr<saiTracking::FrameDispatcher> frameDispatcher;
        const TrackingSetup& tracking = pipelineHandle->getTracking();
        std::shared_ptr<ColorFrameQueue> colorFrames = pipelineHandle->getColorFrames();
        if (tracking.any()) {
            frameDispatcher.reset(new saiTracking::FrameDispatcher(
                tracking.frames, pipelineHandle->getColorOutput(), tracking.chipTemperature, colorFrames));
            // not a pointer to the dispatcher: it is destroyed before the trackers' threads stop
            const std::function<int()> throttleLevel = frameDispatcher->throttleLevelReader();
            if (tracking.hands.enabled) {
                saiHandTracking::Endpoints endpoints = tracking.hands.endpoints;
                endpoints.throttleLevel = throttleLevel;
                handTracker.reset(new saiHandTracking::HandTracker(tracking.hands.settings, endpoints, tracking.intrinsics));
                frameDispatcher->addConsumer(handTracker.get());
            }
            if (tracking.skeleton.enabled) {
                saiSkeletonTracking::SkeletonTracker::Endpoints endpoints = tracking.skeleton.endpoints;
                endpoints.throttleLevel = throttleLevel;
                skeletonTracker.reset(new saiSkeletonTracking::SkeletonTracker(tracking.skeleton.settings, endpoints));
                frameDispatcher->addConsumer(skeletonTracker.get());
            }
        }
        // the session starts the dispatcher once it owns the trackers
        return new SessionWrapper(std::move(session), colorFrames, pipelineHandle->getColorOutput(),
            std::move(handTracker), std::move(skeletonTracker), std::move(frameDispatcher), tracking.intrinsics);
    } catch(const std::exception &e) {
        copyError(errorMsg, e.what());
    } catch (...) {
        copyError(errorMsg, "Unknown native exception while starting the DepthAI session.");
    }

    return nullptr;
}

void sai_depthai_pipeline_print_device_stats(PipelineWrapper* pipelineHandle) {
    assert(pipelineHandle);
    try {
        dai::Device& device = *pipelineHandle->getDevice();
        const auto css = device.getLeonCssCpuUsage();
        const auto mss = device.getLeonMssCpuUsage();
        const auto ddr = device.getDdrMemoryUsage();
        const auto cmx = device.getCmxMemoryUsage();
        const auto temperature = device.getChipTemperature();
        std::clog << "[sai-hand] device: leonCSS " << css.average * 100.0f << "% leonMSS " << mss.average * 100.0f
            << "% ddr " << ddr.used / (1024 * 1024) << "/" << ddr.total / (1024 * 1024) << " MB"
            << " cmx " << cmx.used / 1024 << "/" << cmx.total / 1024 << " kB"
            << " temp " << temperature.average << " C" << std::endl;
    } catch (const std::exception& e) {
        std::clog << "[sai-hand] device stats failed: " << e.what() << std::endl;
    }
}

int sai_depthai_get_last_error(char* buffer, int bufferSize) {
    if (buffer == nullptr || bufferSize <= 0) return static_cast<int>(g_lastError.size());
    strncpy(buffer, g_lastError.c_str(), static_cast<std::size_t>(bufferSize) - 1);
    buffer[bufferSize - 1] = '\0';
    return static_cast<int>(g_lastError.size());
}

void sai_depthai_pipeline_release(PipelineWrapper* pipelineHandle) {
    if (pipelineHandle) delete pipelineHandle;
}

bool sai_depthai_session_has_output(const SessionWrapper* sessionHandle) {
    assert(sessionHandle);
    return sessionHandle->getHandle()->hasOutput();
}

VioOutputWrapper* sai_depthai_session_get_output(SessionWrapper* sessionHandle) {
    assert(sessionHandle);
    return new VioOutputWrapper(sessionHandle->getHandle()->getOutput());
}

VioOutputWrapper* sai_depthai_session_wait_for_output(SessionWrapper* sessionHandle) {
    assert(sessionHandle);
    return new VioOutputWrapper(sessionHandle->getHandle()->waitForOutput());
}

ColorFrameWrapper* sai_depthai_session_get_color_frame(const SessionWrapper* sessionHandle) {
    assert(sessionHandle);
    // With a tracker the frame dispatcher reads the color queue. Otherwise read it here.
    if (!sessionHandle->getFrameDispatcher()) {
        if (const auto colorOutput = sessionHandle->getColorOutput()) {
            std::shared_ptr<dai::ImgFrame> frame;
            while (auto nextFrame = colorOutput->tryGet<dai::ImgFrame>()) {
                frame = nextFrame;
            }
            if (frame) sessionHandle->getColorFrames()->push(frame);
        }
    }

    std::shared_ptr<dai::ImgFrame> frame = sessionHandle->getColorFrames()->getLatest();
    return frame ? new ColorFrameWrapper(frame) : nullptr;
}

unsigned int sai_color_frame_get_width(const ColorFrameWrapper* colorFrameHandle) {
    assert(colorFrameHandle);
    return colorFrameHandle->getHandle()->getWidth();
}

unsigned int sai_color_frame_get_height(const ColorFrameWrapper* colorFrameHandle) {
    assert(colorFrameHandle);
    return colorFrameHandle->getHandle()->getHeight();
}

int64_t sai_color_frame_get_sequence_number(const ColorFrameWrapper* colorFrameHandle) {
    assert(colorFrameHandle);
    return colorFrameHandle->getHandle()->getSequenceNum();
}

double sai_color_frame_get_timestamp(const ColorFrameWrapper* colorFrameHandle) {
    assert(colorFrameHandle);
    return std::chrono::duration<double>(
        colorFrameHandle->getHandle()->getTimestampDevice().time_since_epoch()).count();
}

const uint8_t* sai_color_frame_get_data(const ColorFrameWrapper* colorFrameHandle) {
    assert(colorFrameHandle);
    return colorFrameHandle->getHandle()->getData().data();
}

unsigned int sai_color_frame_get_data_size(const ColorFrameWrapper* colorFrameHandle) {
    assert(colorFrameHandle);
    return static_cast<unsigned int>(colorFrameHandle->getHandle()->getData().size());
}

void sai_color_frame_release(const ColorFrameWrapper* colorFrameHandle) {
    if (colorFrameHandle) delete colorFrameHandle;
}

int sai_hand_tracking_float_stride() {
    return saiHandTracking::kHandFloatStride;
}

int sai_depthai_session_get_hand_frame(
        const SessionWrapper* sessionHandle,
        int64_t afterSequence,
        int64_t* sequence,
        double* deviceTimestamp,
        double* latencyMs,
        float* buffer,
        int bufferFloats) {
    assert(sessionHandle);
    const saiHandTracking::HandTracker* tracker = sessionHandle->getHandTracker();
    if (tracker == nullptr) return -2;
    if (!tracker->isOn()) return -1;
    const std::shared_ptr<const saiHandTracking::HandFrame> frame = tracker->getLatest();
    if (!frame || frame->sequence <= afterSequence) return -1;

    if (sequence) *sequence = frame->sequence;
    if (deviceTimestamp) *deviceTimestamp = frame->deviceTimestamp;
    if (latencyMs) *latencyMs = frame->latencyMs;

    const int stride = saiHandTracking::kHandFloatStride;
    const int capacity = buffer != nullptr ? bufferFloats / stride : 0;
    const int count = std::min(static_cast<int>(frame->hands.size()), capacity);
    for (int i = 0; i < count; ++i) {
        const saiHandTracking::TrackedHand& hand = frame->hands[i];
        float* out = buffer + i * stride;
        out[0] = static_cast<float>(hand.id);
        out[1] = hand.landmarkScore;
        out[2] = hand.handedness;
        out[3] = static_cast<float>(hand.gesture);
        out[4] = hand.rotation;
        out[5] = hand.handScale;
        out[6] = hand.stereoDepth;
        out[7] = hand.placed ? 1.0f : 0.0f;
        std::copy(hand.imageLandmarks.begin(), hand.imageLandmarks.end(), out + 8);
        std::copy(hand.cameraLandmarks.begin(), hand.cameraLandmarks.end(), out + 8 + 63);
        std::copy(hand.worldLandmarks.begin(), hand.worldLandmarks.end(), out + 8 + 126);
    }
    return count;
}

bool sai_depthai_session_get_hand_info(
        const SessionWrapper* sessionHandle,
        float* intrinsics,
        int* width,
        int* height) {
    assert(sessionHandle);
    const saiHandTracking::HandTracker* tracker = sessionHandle->getHandTracker();
    if (tracker == nullptr) return false;
    const saiHandTracking::Intrinsics& k = tracker->getIntrinsics();
    if (intrinsics) {
        intrinsics[0] = k.fx;
        intrinsics[1] = k.fy;
        intrinsics[2] = k.cx;
        intrinsics[3] = k.cy;
    }
    const std::shared_ptr<dai::ImgFrame> color = sessionHandle->getColorFrames()->getLatest();
    if (width) *width = color ? static_cast<int>(color->getWidth()) : 0;
    if (height) *height = color ? static_cast<int>(color->getHeight()) : 0;
    return k.valid();
}

bool sai_depthai_session_get_hand_status(
        const SessionWrapper* sessionHandle,
        float* chipTemperature,
        int* throttleLevel,
        bool* stalled) {
    assert(sessionHandle);
    const saiHandTracking::HandTracker* tracker = sessionHandle->getHandTracker();
    if (tracker == nullptr) return false;
    const saiHandTracking::HandTrackerStatus status = tracker->getStatus();
    const saiTracking::FrameDispatcher* frames = sessionHandle->getFrameDispatcher();
    if (chipTemperature) *chipTemperature = frames ? frames->chipTemperature() : 0.0f;
    if (throttleLevel) *throttleLevel = frames ? frames->throttleLevel() : 0;
    if (stalled) *stalled = status.stalled;
    return true;
}

void sai_depthai_session_set_tracking(SessionWrapper* sessionHandle, bool handsOn, bool skeletonOn) {
    assert(sessionHandle);
    if (saiHandTracking::HandTracker* hands = sessionHandle->getHandTracker()) hands->setOn(handsOn);
    if (saiSkeletonTracking::SkeletonTracker* skeleton = sessionHandle->getSkeletonTracker()) skeleton->setOn(skeletonOn);
}

int sai_skeleton_tracking_float_stride() {
    return saiSkeletonTracking::kSkeletonFloatStride;
}

int sai_depthai_session_get_skeleton_frame(
        const SessionWrapper* sessionHandle,
        int64_t afterSequence,
        int64_t* sequence,
        double* deviceTimestamp,
        double* latencyMs,
        float* buffer,
        int bufferFloats) {
    assert(sessionHandle);
    const saiSkeletonTracking::SkeletonTracker* tracker = sessionHandle->getSkeletonTracker();
    if (tracker == nullptr) return -2;
    if (!tracker->isOn()) return -1;
    const std::shared_ptr<const saiSkeletonTracking::SkeletonFrame> frame = tracker->getLatest();
    if (!frame || frame->sequence <= afterSequence) return -1;
    if (buffer == nullptr || bufferFloats < saiSkeletonTracking::kSkeletonFloatStride) return -1;

    if (sequence) *sequence = frame->sequence;
    if (deviceTimestamp) *deviceTimestamp = frame->deviceTimestamp;
    if (latencyMs) *latencyMs = frame->latencyMs;
    const saiSkeletonTracking::SkeletonResult& r = frame->result;
    const float width = static_cast<float>(std::max(1, frame->width));
    const float height = static_cast<float>(std::max(1, frame->height));
    buffer[0] = r.personFound ? 1.0f : 0.0f;
    buffer[1] = r.torsoScore;
    buffer[2] = r.crop.x / width;
    buffer[3] = r.crop.y / height;
    buffer[4] = (r.crop.x + r.crop.size) / width;
    buffer[5] = (r.crop.y + r.crop.size) / height;
    std::copy(r.joints.begin(), r.joints.end(), buffer + 6);
    return 1;
}

bool sai_depthai_session_get_skeleton_status(const SessionWrapper* sessionHandle, bool* stalled) {
    assert(sessionHandle);
    const saiSkeletonTracking::SkeletonTracker* tracker = sessionHandle->getSkeletonTracker();
    if (tracker == nullptr) return false;
    if (stalled) *stalled = tracker->stalled();
    return true;
}

bool sai_depthai_session_get_color_info(
        const SessionWrapper* sessionHandle,
        float* intrinsics,
        int* width,
        int* height) {
    assert(sessionHandle);
    if (!sessionHandle->getFrameDispatcher()) return false;
    const saiHandTracking::Intrinsics& k = sessionHandle->getColorIntrinsics();
    if (intrinsics) {
        intrinsics[0] = k.fx;
        intrinsics[1] = k.fy;
        intrinsics[2] = k.cx;
        intrinsics[3] = k.cy;
    }
    const std::shared_ptr<dai::ImgFrame> color = sessionHandle->getColorFrames()->getLatest();
    if (width) *width = color ? static_cast<int>(color->getWidth()) : 0;
    if (height) *height = color ? static_cast<int>(color->getHeight()) : 0;
    return k.valid();
}

bool sai_depthai_session_hand_replay_finished(const SessionWrapper* sessionHandle) {
    assert(sessionHandle);
    const saiTracking::FrameDispatcher* frames = sessionHandle->getFrameDispatcher();
    return frames != nullptr && frames->replayFinished();
}

void sai_depthai_session_add_trigger(
        SessionWrapper* sessionHandle,
        double t,
        int tag) {
    assert(sessionHandle);
    sessionHandle->getHandle()->addTrigger(t, tag);
}

void sai_depthai_session_add_absolute_pose(
        SessionWrapper* sessionHandle,
        spectacularAI::Pose pose,
        Matrix3dWrapper positionCovariance,
        double orientationVariance) {
    assert(sessionHandle);
    sessionHandle->getHandle()->addAbsolutePose(
        pose,
        reinterpret_cast<spectacularAI::Matrix3d&>(positionCovariance),
        orientationVariance);
}

spectacularAI::CameraPose* sai_depthai_session_get_rgb_camera_pose(
    SessionWrapper* sessionHandle,
        const VioOutputWrapper* vioOutputHandle) {
    assert(sessionHandle);
    spectacularAI::CameraPose* cameraPose = new spectacularAI::CameraPose();
    *cameraPose = sessionHandle->getHandle()->getRgbCameraPose(*vioOutputHandle->getHandle());
    return cameraPose;
}

void sai_depthai_session_release(SessionWrapper* sessionHandle) {
    if (sessionHandle) delete sessionHandle;
}
