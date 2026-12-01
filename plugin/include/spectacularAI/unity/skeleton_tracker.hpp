#pragma once

// Threaded skeleton tracker (MoveNet SinglePose Lightning, one person) running next to the Spectacular AI VIO and the
// hand tracker. The network is an extra node of the same DepthAI pipeline; this class feeds it with crops of the colour
// frames from a worker thread and decodes the results, so that Unity's main thread never blocks on the device.

#include "skeleton_tracking.hpp"
#include "frame_dispatcher.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace dai {
class DataInputQueue;
class DataOutputQueue;
class ImgFrame;
}

namespace saiSkeletonTracking {

/** Number of floats per result in the flat output buffer, see sai_depthai_session_get_skeleton_frame */
constexpr int kSkeletonFloatStride = 6 + kNumSkeletonJoints * 3;

struct SkeletonFrame {
    int64_t sequence = -1;        // colour frame sequence number
    double deviceTimestamp = 0.0; // seconds, device clock, same clock as the VIO pose times
    double latencyMs = 0.0;       // frame arrival on host -> result
    int width = 0;
    int height = 0;
    SkeletonResult result;
};

class SkeletonTracker : public saiTracking::FrameConsumer {
public:
    struct Settings {
        // A network answer later than this counts as a timeout, this many timeouts in a row as a stall
        int networkTimeoutMs = 500;
        int stallTimeouts = 2;
        // Optional JSON lines log with every result
        std::string logPath;
        // Colour order of the network input (MoveNet expects RGB; see README)
        bool inputBgr = false;
        // Reduce the rate when the chip is hot. Off in offline replay, where every frame is processed.
        bool pacing = true;
    };

    struct Endpoints {
        std::shared_ptr<dai::DataInputQueue> input;
        std::shared_ptr<dai::DataOutputQueue> output;
        // Optional: work reduction level because the chip is hot (0 = none .. 3), see FrameDispatcher
        std::function<int()> throttleLevel;
    };

    SkeletonTracker(const Settings& settings, const Endpoints& endpoints);
    ~SkeletonTracker() override;

    SkeletonTracker(const SkeletonTracker&) = delete;
    SkeletonTracker& operator=(const SkeletonTracker&) = delete;

    void offerFrame(const std::shared_ptr<dai::ImgFrame>& frame, bool waitUntilProcessed) override;
    void restartTracking() override { _restartRequested = true; }

    /** Off: the network gets no inputs, no results are published, the next "on" starts from the whole frame */
    void setOn(bool on);
    bool isOn() const { return _on.load(); }

    std::shared_ptr<const SkeletonFrame> getLatest() const;
    /** True when the network stopped answering */
    bool stalled() const { return _stalled.load(); }

private:
    void run();
    bool skipForHeat(int level);

    const Settings _settings;
    const Endpoints _endpoints;
    mutable std::mutex _mutex;
    std::shared_ptr<const SkeletonFrame> _latest;
    std::atomic<bool> _stop{false};
    std::atomic<bool> _on{true};
    std::atomic<bool> _restartRequested{false};
    std::atomic<bool> _stalled{false};
    saiTracking::FrameSlot _frames;
    int64_t _heatCounter = 0;
    std::chrono::steady_clock::time_point _lastRun;
    std::thread _thread;
};

}
