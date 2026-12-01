#pragma once

// Reads the colour frames once (live from the device, or from a recording) and hands them to Unity and to the
// trackers (hands, skeleton), each on its own thread. Also watches the chip temperature for all of them.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dai {
class DataOutputQueue;
class ImgFrame;
}

/** Latest color frame, for Unity (sai_depthai_session_get_color_frame) */
struct ColorFrameQueue {
    void push(const std::shared_ptr<dai::ImgFrame>& frame) {
        std::lock_guard<std::mutex> lock(_mutex);
        _latest = frame;
    }

    std::shared_ptr<dai::ImgFrame> getLatest() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _latest;
    }

private:
    mutable std::mutex _mutex;
    std::shared_ptr<dai::ImgFrame> _latest;
};

namespace saiTracking {

/** A tracker that gets the colour frames from the FrameDispatcher */
class FrameConsumer {
public:
    virtual ~FrameConsumer() = default;
    /**
     * Called from the dispatcher thread for every frame. The consumer keeps only the latest one. With
     * waitUntilProcessed (offline replay, not real time) the call returns only after the consumer processed the frame,
     * so that no frame is skipped.
     */
    virtual void offerFrame(const std::shared_ptr<dai::ImgFrame>& frame, bool waitUntilProcessed) = 0;
    /** A looping replay starts again from its first frame: forget the tracking state (thread safe) */
    virtual void restartTracking() {}
};

/**
 * Latest-frame hand-off between the dispatcher thread and a consumer's worker thread, with the optional wait for
 * offline replay. Used by the trackers to implement FrameConsumer.
 */
class FrameSlot {
public:
    /** Dispatcher side */
    void offer(const std::shared_ptr<dai::ImgFrame>& frame, bool waitUntilProcessed);
    /** Worker side: the newest frame not taken yet, or null after timeoutMs (or when closed) */
    std::shared_ptr<dai::ImgFrame> take(int timeoutMs);
    /** Worker side: the frame taken last is done (releases a waiting offer) */
    void done();
    /** Releases a waiting offer for good, e.g. when the worker stops */
    void close();

private:
    std::mutex _mutex;
    std::condition_variable _changed;
    std::shared_ptr<dai::ImgFrame> _frame;
    int64_t _offered = 0;
    int64_t _taken = 0;
    int64_t _done = 0;
    bool _closed = false;
};

class FrameDispatcher {
public:
    struct Settings {
        // Offline testing: frames recorded by the example (color.raw) instead of the camera
        std::string replayPath;
        bool replayRealtime = false;
        // Restart the replay from the beginning at the end of the file (stress tests)
        bool replayLoop = false;
        // Above this chip temperature (Celsius) the trackers reduce their work in steps (levels 1..3)
        float throttleStartC = 88.0f;
    };

    FrameDispatcher(const Settings& settings, std::shared_ptr<dai::DataOutputQueue> color,
        std::function<float()> chipTemperature, std::shared_ptr<ColorFrameQueue> unityFrames);
    ~FrameDispatcher();

    FrameDispatcher(const FrameDispatcher&) = delete;
    FrameDispatcher& operator=(const FrameDispatcher&) = delete;

    /** Before start() */
    void addConsumer(FrameConsumer* consumer);
    void start();

    bool replayFinished() const { return _replayFinished.load(); }
    float chipTemperature() const { return _chipTemperature.load(); }
    /** 0 = full speed, 1..3 = the chip is hot, the trackers reduce their work */
    int throttleLevel() const { return _throttleLevel->load(); }
    /**
     * The throttle level for the trackers. It shares the level with the dispatcher, so it stays valid when the
     * dispatcher is destroyed before the trackers' threads stop (the session's shutdown order).
     */
    std::function<int()> throttleLevelReader() const {
        std::shared_ptr<const std::atomic<int>> level = _throttleLevel;
        return [level]() { return level->load(); };
    }

private:
    void run();
    void pollTemperature();

    const Settings _settings;
    const std::shared_ptr<dai::DataOutputQueue> _color;
    const std::function<float()> _readChipTemperature;
    const std::shared_ptr<ColorFrameQueue> _unityFrames;
    std::vector<FrameConsumer*> _consumers;
    std::atomic<bool> _stop{false};
    std::atomic<bool> _replayFinished{false};
    std::atomic<float> _chipTemperature{0.0f};
    const std::shared_ptr<std::atomic<int>> _throttleLevel = std::make_shared<std::atomic<int>>(0);
    std::chrono::steady_clock::time_point _lastTemperaturePoll;
    std::thread _thread;
};

/** Throttle level for a chip temperature: 0 below throttleStartC, then 1, 2, 3 at +0, +6, +10 C */
int throttleLevelFor(float temperature, float throttleStartC);

}
