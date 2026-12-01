#include "../include/spectacularAI/unity/frame_dispatcher.hpp"

#include <depthai/depthai.hpp>
#include <depthai/device/DataQueue.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>

#include <fstream>
#include <iostream>

namespace saiTracking {
namespace {

using Clock = std::chrono::steady_clock;

// Frames recorded by the example (SAI_RECORD_DIR), see examples/main_depthai.cpp
class ReplayReader {
public:
    bool open(const std::string& path) {
        _file.close();
        _file.clear();
        _file.open(path, std::ios::binary);
        return _file.is_open();
    }

    // Returns false at the end of the file
    bool next(std::shared_ptr<dai::ImgFrame>& frame, double& recordedHostTime) {
        Header header;
        if (!_file.read(reinterpret_cast<char*>(&header), sizeof(header))) return false;
        if (header.dataSize <= 0 || header.dataSize > 64 * 1024 * 1024) return false;
        std::vector<std::uint8_t> data(static_cast<std::size_t>(header.dataSize));
        if (!_file.read(reinterpret_cast<char*>(data.data()), header.dataSize)) return false;

        frame = std::make_shared<dai::ImgFrame>();
        frame->setType(dai::ImgFrame::Type::RGB888p);
        frame->setSize(static_cast<unsigned int>(header.width), static_cast<unsigned int>(header.height));
        frame->setData(std::move(data));
        frame->setSequenceNum(header.sequence);
        frame->setTimestampDevice(std::chrono::time_point<Clock, Clock::duration>(
            std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(header.deviceTimestamp))));
        recordedHostTime = header.hostTime;
        return true;
    }

private:
    struct Header {
        int64_t sequence;
        double deviceTimestamp;
        double hostTime;
        int32_t width;
        int32_t height;
        int32_t dataSize;
        int32_t reserved;
    };
    std::ifstream _file;
};

}

// --- FrameSlot ---

void FrameSlot::offer(const std::shared_ptr<dai::ImgFrame>& frame, bool waitUntilProcessed) {
    std::unique_lock<std::mutex> lock(_mutex);
    if (_closed) return;
    _frame = frame;
    const int64_t sequence = ++_offered;
    _changed.notify_all();
    if (waitUntilProcessed) {
        _changed.wait(lock, [this, sequence]() { return _closed || _done >= sequence; });
    }
}

std::shared_ptr<dai::ImgFrame> FrameSlot::take(int timeoutMs) {
    std::unique_lock<std::mutex> lock(_mutex);
    _changed.wait_for(lock, std::chrono::milliseconds(timeoutMs), [this]() { return _closed || _taken < _offered; });
    if (_closed || _taken >= _offered) return nullptr;
    _taken = _offered;
    return _frame;
}

void FrameSlot::done() {
    std::lock_guard<std::mutex> lock(_mutex);
    _done = _taken;
    _changed.notify_all();
}

void FrameSlot::close() {
    std::lock_guard<std::mutex> lock(_mutex);
    _closed = true;
    _frame.reset();
    _changed.notify_all();
}

// --- FrameDispatcher ---

int throttleLevelFor(float temperature, float throttleStartC) {
    const float over = temperature - throttleStartC;
    return temperature <= 0.0f || over < 0.0f ? 0 : (over < 6.0f ? 1 : (over < 10.0f ? 2 : 3));
}

FrameDispatcher::FrameDispatcher(const Settings& settings, std::shared_ptr<dai::DataOutputQueue> color,
        std::function<float()> chipTemperature, std::shared_ptr<ColorFrameQueue> unityFrames) :
        _settings(settings), _color(std::move(color)), _readChipTemperature(std::move(chipTemperature)),
        _unityFrames(std::move(unityFrames)), _lastTemperaturePoll(Clock::now() - std::chrono::seconds(10)) {}

FrameDispatcher::~FrameDispatcher() {
    _stop = true;
    if (_thread.joinable()) _thread.join();
}

void FrameDispatcher::addConsumer(FrameConsumer* consumer) {
    if (consumer) _consumers.push_back(consumer);
}

void FrameDispatcher::start() {
    _thread = std::thread([this]() {
        try {
            run();
        } catch (const std::exception& e) {
            std::cerr << "[sai-frames] dispatcher thread stopped: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "[sai-frames] dispatcher thread stopped: unknown exception" << std::endl;
        }
        _replayFinished = true;
    });
}

void FrameDispatcher::pollTemperature() {
    if (!_readChipTemperature || Clock::now() - _lastTemperaturePoll < std::chrono::seconds(1)) return;
    _lastTemperaturePoll = Clock::now();
    try {
        const float temperature = _readChipTemperature();
        _chipTemperature = temperature;
        const int level = throttleLevelFor(temperature, _settings.throttleStartC);
        if (level != _throttleLevel->load()) {
            std::cerr << "[sai-hand] chip temperature " << temperature << " C, work reduction level " << level << std::endl;
        }
        _throttleLevel->store(level);
    } catch (const std::exception&) {
    }
}

void FrameDispatcher::run() {
    const bool replay = !_settings.replayPath.empty();
    const bool waitForConsumers = replay && !_settings.replayRealtime;
    ReplayReader reader;
    if (replay && !reader.open(_settings.replayPath)) {
        std::cerr << "[sai-hand] cannot open replay file " << _settings.replayPath << std::endl;
        return;
    }
    const auto replayStart = Clock::now();
    double firstRecordedTime = -1.0;
    int64_t lastSequence = -1;

    while (!_stop) {
        pollTemperature();

        std::shared_ptr<dai::ImgFrame> frame;
        if (replay) {
            double recordedTime = 0.0;
            if (!reader.next(frame, recordedTime)) {
                if (!_settings.replayLoop || !reader.open(_settings.replayPath)) break;
                // new loop: the trackers start again from the same state
                for (FrameConsumer* consumer : _consumers) consumer->restartTracking();
                lastSequence = -1;
                firstRecordedTime = -1.0;
                continue;
            }
            if (firstRecordedTime < 0.0) firstRecordedTime = recordedTime;
            if (_settings.replayRealtime) {
                const double due = recordedTime - firstRecordedTime;
                const double elapsed = std::chrono::duration<double>(Clock::now() - replayStart).count();
                if (elapsed > due + 0.034) continue; // behind: drop the frame like the live camera would
                if (due > elapsed) std::this_thread::sleep_for(std::chrono::duration<double>(due - elapsed));
            }
            // replayed frames arrive now (latency is measured from the host arrival time)
            frame->setTimestamp(Clock::now());
        } else {
            if (!_color) break;
            bool timedOut = false;
            frame = _color->get<dai::ImgFrame>(std::chrono::milliseconds(100), timedOut);
            if (timedOut || !frame) continue;
            while (auto newer = _color->tryGet<dai::ImgFrame>()) frame = newer;
        }
        if (frame->getSequenceNum() == lastSequence) continue;
        lastSequence = frame->getSequenceNum();

        if (_unityFrames) _unityFrames->push(frame);
        for (FrameConsumer* consumer : _consumers) consumer->offerFrame(frame, waitForConsumers);
    }
    if (replay) _replayFinished = true;
}

}
