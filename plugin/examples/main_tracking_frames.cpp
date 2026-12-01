// Unit tests for the frame hand-off between the FrameDispatcher and the trackers (no camera needed).
// Run under AddressSanitizer too (see README): the throttle reader must stay valid after the dispatcher is gone.
#include "../include/spectacularAI/unity/frame_dispatcher.hpp"

#include <depthai/pipeline/datatype/ImgFrame.hpp>

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK failed: " #condition " (line " << __LINE__ << ")" << std::endl; \
            return 1; \
        } \
    } while (0)

namespace {

std::shared_ptr<dai::ImgFrame> frameWithSequence(int64_t sequence) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setSequenceNum(sequence);
    return frame;
}

}

int main() {
    using namespace saiTracking;

    // --- throttle levels ---
    CHECK(throttleLevelFor(0.0f, 88.0f) == 0);   // unknown temperature
    CHECK(throttleLevelFor(80.0f, 88.0f) == 0);
    CHECK(throttleLevelFor(90.0f, 88.0f) == 1);
    CHECK(throttleLevelFor(95.0f, 88.0f) == 2);
    CHECK(throttleLevelFor(99.0f, 88.0f) == 3);

    // --- the throttle reader the trackers get outlives the dispatcher (session shutdown order) ---
    std::function<int()> reader;
    {
        FrameDispatcher dispatcher(FrameDispatcher::Settings(), nullptr, nullptr, std::make_shared<ColorFrameQueue>());
        reader = dispatcher.throttleLevelReader();
        CHECK(reader() == 0);
    }
    CHECK(reader() == 0);

    // --- FrameSlot: the worker gets the newest frame, older ones are skipped ---
    {
        FrameSlot slot;
        slot.offer(frameWithSequence(1), false);
        slot.offer(frameWithSequence(2), false);
        const auto frame = slot.take(10);
        CHECK(frame && frame->getSequenceNum() == 2);
        slot.done();
        CHECK(!slot.take(10));  // nothing new
    }

    // --- FrameSlot: lockstep offer returns only after done() ---
    {
        FrameSlot slot;
        bool returned = false;
        std::thread dispatcher([&]() {
            slot.offer(frameWithSequence(7), true);
            returned = true;
        });
        const auto frame = slot.take(1000);
        CHECK(frame && frame->getSequenceNum() == 7);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        CHECK(!returned);
        slot.done();
        dispatcher.join();
        CHECK(returned);
    }

    // --- FrameSlot: close() releases a waiting offer (worker stopped) ---
    {
        FrameSlot slot;
        std::thread dispatcher([&]() { slot.offer(frameWithSequence(9), true); });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        slot.close();
        dispatcher.join();
        CHECK(!slot.take(10));
    }

    std::cout << "Tracking frames unit tests passed" << std::endl;
    return 0;
}
