#pragma once

// Threaded hand tracker running next to the Spectacular AI VIO session.
//
// The OAK-D device is owned by the Spectacular AI pipeline. The hand tracking neural networks (palm detection
// and hand landmarks) are extra nodes of the same DepthAI pipeline. This class feeds them from a worker thread
// and decodes the results, so that the Unity main thread never blocks on the device.

#include "hand_tracking.hpp"
#include "frame_dispatcher.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dai {
class DataInputQueue;
class DataOutputQueue;
class ImgFrame;
}

namespace saiHandTracking {

struct TrackedHand {
    int id = 0;                                  // slot of the hand in this frame, 0 or 1
    float landmarkScore = 0.0f;
    float handedness = 0.5f;                     // averaged, > 0.5 means right hand (see README)
    int gesture = 0;
    float rotation = 0.0f;                       // ROI rotation, radians
    float handScale = 1.0f;                      // user hand size relative to the average hand of the model
    float stereoDepth = 0.0f;                    // measured depth at the palm in meters, 0 = not measured
    bool placed = false;                         // cameraLandmarks are valid
    std::array<float, 63> imageLandmarks{};      // x, y normalized in the image, z relative
    std::array<float, 63> cameraLandmarks{};     // meters, camera frame (x right, y down, z forward)
    std::array<float, 63> worldLandmarks{};      // meters, hand centered, image aligned axes
};

struct HandFrame {
    int64_t sequence = -1;                       // color frame sequence number
    double deviceTimestamp = 0.0;                // seconds, device clock, same clock as the VIO pose times
    double latencyMs = 0.0;                      // frame arrival on host -> result
    double processingMs = 0.0;
    int width = 0;
    int height = 0;
    bool palmDetectionRan = false;
    float palmBestScore = 0.0f;                  // best palm detection score of this frame (0..1), when palmDetectionRan
    int skippedCandidates = 0;                   // diagnostics: palm candidates not run through the landmark model, see rejectionMemoryMs
    int palmCrop = -1;                           // diagnostics: crop used by the palm detection (0 center, 1 left, 2 right, 3 whole frame)
    float landmarkBestScore = 0.0f;              // best landmark confidence of this frame, also of rejected hands (diagnostics)
    std::array<float, 4> firstRoi{};             // diagnostics: ROI of the first hand candidate: center x, y, size (square-image pixels), rotation (deg)
    std::vector<TrackedHand> hands;
};

struct Settings {
    float palmScoreThreshold = 0.5f;
    float palmNmsThreshold = 0.3f;
    float landmarkScoreThreshold = 0.5f;
    int maxHands = 2;
    bool solo = false;
    // Duo mode: palm detection is run every N frames when only one hand is tracked, to find the second hand
    int singleHandTolerance = 10;
    bool handednessAverage = true;

    // Pace the work (search interval, heat). Off in offline replay, where every frame is processed.
    bool pacing = true;
    // Optional JSON lines log with every result
    std::string logPath;

    // Power and heat. The networks run on a device that is also busy with the VIO, which gets hot.
    // While no hand is tracked, palm detection is run at most every searchIntervalMs. Most palm runs happen while
    // searching, and each one risks the firmware stall (see README), so not faster than needed: with the 4 search
    // crops a hand is found within 0.8 s.
    int searchIntervalMs = 200;
    // While searching, palm detection looks at one square crop of the frame per run, cycling through the center, the
    // left, the right and the whole frame (letterboxed). A hand is far easier to find when it fills more of the 128 x
    // 128 pixel input of the palm model: in the whole 16:9 frame a hand at arm's length is only ~30 pixels there.
    bool searchCrops = true;
    // A palm candidate that the landmark model rejected is not run through it again for this long (ms) when a
    // candidate shows up at about the same place with a similar palm score: a spot of the scene (a poster, a hand-like
    // shadow) scores above the palm threshold again and again and would cost a landmark run each time. 0 = off.
    int rejectionMemoryMs = 3000;
    // After a tracked hand is lost, palm detection looks around its last place, at the tracking pace, for this long
    // (ms) instead of cycling through the search crops at the idle search pace: the hand comes back within a result
    // or two instead of 0.2-1 s. 0 = off.
    int recoveryMs = 1000;
    // A network answer later than this counts as a timeout, and this many timeouts in a row as a stall. The device
    // firmware sometimes stops running the palm network for good (see README); the sooner it is reported, the sooner
    // the session can be restarted. Normal answers on the ARML: palm <= 117 ms, landmarks <= 142 ms (82 000 runs).
    int networkTimeoutMs = 500;
    int stallTimeouts = 2;
};

struct Endpoints {
    std::shared_ptr<dai::DataOutputQueue> depth;      // optional: stereo depth aligned to the color camera (mm)
    std::shared_ptr<dai::DataInputQueue> palmInput;
    std::shared_ptr<dai::DataOutputQueue> palmOutput;
    std::shared_ptr<dai::DataInputQueue> landmarkInput;
    std::shared_ptr<dai::DataOutputQueue> landmarkOutput;
    // Optional, diagnostics (SAI_HAND_PALM_PASSTHROUGH): the inputs the palm network received
    std::shared_ptr<dai::DataOutputQueue> palmPassthrough;
    // Optional, diagnostics (SAI_HAND_PALM_ECHO): copies of the palm inputs as they leave the XLinkIn node on the device
    std::shared_ptr<dai::DataOutputQueue> palmEcho;
    // Optional: work reduction level because the chip is hot (0 = none .. 3), see FrameDispatcher
    std::function<int()> throttleLevel;
    // Optional, diagnostics: one line with the device CPU and memory use, logged when a network stops answering
    std::function<std::string()> deviceStats;
};

struct HandTrackerStatus {
    float chipTemperature = 0.0f;   // Celsius, 0 = unknown
    // 0 = full speed, 1..3 = increasingly reduced work because the device is hot
    int throttleLevel = 0;
    // True when the neural networks stopped answering (for example an overheated device)
    bool stalled = false;
};

/** Gets the colour frames from the FrameDispatcher (planar RGB preview frames) */
class HandTracker : public saiTracking::FrameConsumer {
public:
    HandTracker(
        const Settings& settings,
        const Endpoints& endpoints,
        const Intrinsics& intrinsics);
    ~HandTracker() override;

    HandTracker(const HandTracker&) = delete;
    HandTracker& operator=(const HandTracker&) = delete;

    std::shared_ptr<const HandFrame> getLatest() const;
    HandTrackerStatus getStatus() const;
    const Intrinsics& getIntrinsics() const { return _intrinsics; }

    void offerFrame(const std::shared_ptr<dai::ImgFrame>& frame, bool waitUntilProcessed) override;
    void restartTracking() override { _restartRequested = true; }

    /**
     * Off: the networks get no inputs and no new results are published; the tracking state is reset so that the next
     * "on" starts with a search. The worker keeps taking the frames. Thread safe.
     */
    void setOn(bool on);
    bool isOn() const { return _on.load(); }

private:
    struct Impl;
    void run();

    const Intrinsics _intrinsics;
    std::unique_ptr<Impl> _impl;
    mutable std::mutex _mutex;
    std::shared_ptr<const HandFrame> _latest;
    HandTrackerStatus _status;
    std::atomic<bool> _stop{false};
    std::atomic<bool> _restartRequested{false};
    std::atomic<bool> _on{true};
    saiTracking::FrameSlot _frames;
    std::thread _thread;
};

}
