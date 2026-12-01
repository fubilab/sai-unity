#include "../include/spectacularAI/unity/skeleton_tracker.hpp"

#include <depthai/depthai.hpp>
#include <depthai/device/DataQueue.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/pipeline/datatype/NNData.hpp>

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

namespace saiSkeletonTracking {
namespace {

using Clock = std::chrono::steady_clock;

double millisecondsSince(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

double wallSeconds() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

double deviceSeconds(const std::shared_ptr<dai::ImgFrame>& frame) {
    return std::chrono::duration<double>(frame->getTimestampDevice().time_since_epoch()).count();
}

void writeLogLine(std::ofstream& log, const SkeletonFrame& frame) {
    const SkeletonResult& r = frame.result;
    log << std::fixed << std::setprecision(4) << "{\"seq\":" << frame.sequence << ",\"t\":" << frame.deviceTimestamp
        << ",\"wall\":" << wallSeconds() << ",\"lat_ms\":" << frame.latencyMs << ",\"person\":" << (r.personFound ? 1 : 0)
        << ",\"torso\":" << r.torsoScore << ",\"crop\":[" << r.crop.x << "," << r.crop.y << "," << r.crop.size
        << "],\"joints\":[";
    for (std::size_t i = 0; i < r.joints.size(); ++i) log << (i ? "," : "") << r.joints[i];
    log << "]}" << std::defaultfloat << "\n";
    log.flush();
}

}

SkeletonTracker::SkeletonTracker(const Settings& settings, const Endpoints& endpoints) :
        _settings(settings), _endpoints(endpoints), _lastRun(Clock::now() - std::chrono::seconds(10)) {
    _thread = std::thread([this]() {
        try {
            run();
        } catch (const std::exception& e) {
            std::cerr << "[sai-skeleton] tracker thread stopped: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "[sai-skeleton] tracker thread stopped: unknown exception" << std::endl;
        }
        _frames.close();
    });
}

SkeletonTracker::~SkeletonTracker() {
    _stop = true;
    if (_thread.joinable()) _thread.join();
}

void SkeletonTracker::offerFrame(const std::shared_ptr<dai::ImgFrame>& frame, bool waitUntilProcessed) {
    _frames.offer(frame, waitUntilProcessed);
}

void SkeletonTracker::setOn(bool on) {
    if (!on && _on.load()) _restartRequested = true;
    if (on && !_on.load()) {
        // a result from before the switch-off (or finished after it) must not come back as new
        std::lock_guard<std::mutex> lock(_mutex);
        _latest.reset();
    }
    _on = on;
}

std::shared_ptr<const SkeletonFrame> SkeletonTracker::getLatest() const {
    std::lock_guard<std::mutex> lock(_mutex);
    return _latest;
}

// Level 1: every other frame, level 2: one frame of three, level 3: at most two results per second
bool SkeletonTracker::skipForHeat(int level) {
    if (!_settings.pacing || level <= 0) return false;
    ++_heatCounter;
    if (level == 1) return _heatCounter % 2 != 0;
    if (level == 2) return _heatCounter % 3 != 0;
    return millisecondsSince(_lastRun) < 500.0;
}

void SkeletonTracker::run() {
    std::ofstream log;
    if (!_settings.logPath.empty()) log.open(_settings.logPath, std::ios::app);

    std::vector<std::uint8_t> input;
    SkeletonCrop crop;
    bool cropValid = false;
    int cropWidth = 0, cropHeight = 0;
    int64_t lastSequence = -1;
    int consecutiveTimeouts = 0;
    long sent = 0, answered = 0;
    std::vector<float> latencies;
    Clock::time_point lastStats = Clock::now();

    while (!_stop) {
        if (_restartRequested.exchange(false)) {
            cropValid = false;
            consecutiveTimeouts = 0;
            lastSequence = -1;
            _stalled = false;
        }
        if (!_on.load()) {
            if (_frames.take(100)) _frames.done();
            continue;
        }

        const std::shared_ptr<dai::ImgFrame> frame = _frames.take(100);
        if (!frame) continue;
        struct Done {
            saiTracking::FrameSlot& slot;
            ~Done() { slot.done(); }
        } done{_frames};
        if (frame->getSequenceNum() == lastSequence) continue;
        lastSequence = frame->getSequenceNum();
        const int level = _endpoints.throttleLevel ? _endpoints.throttleLevel() : 0;
        if (skipForHeat(level)) continue;
        // a stalled network: do not hammer the device
        if (consecutiveTimeouts >= _settings.stallTimeouts && millisecondsSince(_lastRun) < 500.0) continue;
        _lastRun = Clock::now();

        const int width = static_cast<int>(frame->getWidth());
        const int height = static_cast<int>(frame->getHeight());
        const std::vector<std::uint8_t>& pixels = frame->getData();
        if (width <= 0 || height <= 0 || pixels.size() < static_cast<std::size_t>(width) * height * 3) continue;
        if (!cropValid || width != cropWidth || height != cropHeight) {
            crop = initialSkeletonCrop(width, height);
            cropValid = true;
            cropWidth = width;
            cropHeight = height;
        }

        makeSkeletonInput(pixels.data(), width, height, crop, input, _settings.inputBgr);
        while (_endpoints.output->tryGet<dai::NNData>()) {}
        auto message = std::make_shared<dai::ImgFrame>();
        message->setType(dai::ImgFrame::Type::RGB888p);
        message->setSize(kSkeletonInputSize, kSkeletonInputSize);
        message->setSequenceNum(frame->getSequenceNum());
        message->setData(input);
        _endpoints.input->send(message);
        ++sent;

        bool timedOut = false;
        const auto inference = _endpoints.output->get<dai::NNData>(
            std::chrono::milliseconds(_settings.networkTimeoutMs), timedOut);
        if (timedOut || !inference) {
            ++consecutiveTimeouts;
            if (consecutiveTimeouts <= 10 || consecutiveTimeouts % 30 == 0) {
                std::cerr << "[sai-skeleton] skeleton inference timed out (" << consecutiveTimeouts << ") wall "
                    << std::fixed << std::setprecision(3) << wallSeconds() << std::defaultfloat << " sent " << sent
                    << std::endl;
            }
            _stalled = consecutiveTimeouts >= _settings.stallTimeouts;
            continue;
        }
        consecutiveTimeouts = 0;
        _stalled = false;
        ++answered;

        std::vector<float> raw = inference->getLayerFp16("Identity");
        if (raw.size() < static_cast<std::size_t>(kNumSkeletonJoints * 3)) raw = inference->getFirstLayerFp16();
        auto result = std::make_shared<SkeletonFrame>();
        result->sequence = frame->getSequenceNum();
        result->deviceTimestamp = deviceSeconds(frame);
        result->latencyMs = std::chrono::duration<double, std::milli>(Clock::now() - frame->getTimestamp()).count();
        result->width = width;
        result->height = height;
        result->result = decodeSkeleton(raw, crop, width, height);
        crop = nextSkeletonCrop(result->result, width, height);
        latencies.push_back(static_cast<float>(result->latencyMs));
        if (log.is_open()) writeLogLine(log, *result);
        // not when switched off (or off and on again) while this frame was processed
        if (_on.load() && !_restartRequested.load()) {
            std::lock_guard<std::mutex> lock(_mutex);
            _latest = result;
        }

        if (millisecondsSince(lastStats) > 5000.0) {
            lastStats = Clock::now();
            std::sort(latencies.begin(), latencies.end());
            std::clog << "[sai-skeleton] wall " << std::fixed << std::setprecision(3) << wallSeconds() << std::defaultfloat
                << " sent " << sent << " answered " << answered << " latency_ms median "
                << (latencies.empty() ? 0.0f : latencies[latencies.size() / 2]) << " p90 "
                << (latencies.empty() ? 0.0f : latencies[latencies.size() * 9 / 10]) << std::endl;
            latencies.clear();
        }
    }
}

}
