// Unit tests for the pure hand tracking algorithms (no camera needed).
#include "../include/spectacularAI/unity/hand_tracking.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK failed: " #condition " (line " << __LINE__ << ")" << std::endl; \
            return 1; \
        } \
    } while (0)

int main() {
    using namespace saiHandTracking;

    // --- anchors and palm decoding ---
    const auto& anchors = palmAnchors();
    CHECK(anchors.size() == 896);

    std::vector<float> scores(anchors.size(), -10.0f);
    std::vector<float> regressors(anchors.size() * 18, 0.0f);
    scores[0] = 10.0f;
    regressors[2] = 32.0f;
    regressors[3] = 32.0f;
    const auto detections = decodePalmDetections(scores, regressors, 0.5f, true);
    CHECK(detections.size() == 1);
    CHECK(detections[0].pdScore > 0.99f);
    CHECK(std::fabs(detections[0].pdBox[2] - 0.25f) < 0.0001f);
    CHECK(std::fabs(detections[0].pdBox[3] - 0.25f) < 0.0001f);

    // --- NMS keeps the best of two overlapping boxes ---
    HandRegion a, b, c;
    a.pdScore = 0.9f; a.pdBox = {{0.10f, 0.10f, 0.20f, 0.20f}};
    b.pdScore = 0.8f; b.pdBox = {{0.11f, 0.11f, 0.20f, 0.20f}};
    c.pdScore = 0.7f; c.pdBox = {{0.60f, 0.60f, 0.20f, 0.20f}};
    const auto kept = nonMaxSuppression({b, c, a}, 0.3f, 2);
    CHECK(kept.size() == 2);
    CHECK(kept[0].pdScore == 0.9f && kept[1].pdScore == 0.7f);

    // --- metric placement: project a known 3D hand, check that the translation is recovered ---
    Intrinsics k;
    k.fx = 386.8f; k.fy = 386.8f; k.cx = 317.1f; k.cy = 181.8f;
    const float rotation = 0.4f;
    const float trueT[3] = {0.07f, -0.03f, 0.55f};
    std::array<float, 63> worldRoi{};
    std::array<float, 42> pixels{};
    for (int i = 0; i < kNumLandmarks; ++i) {
        // some hand like cloud in the ROI frame
        const float x = 0.09f * std::sin(i * 0.9f);
        const float y = 0.10f * std::cos(i * 0.7f) - 0.03f;
        const float z = 0.03f * std::sin(i * 1.7f);
        worldRoi[i * 3] = x; worldRoi[i * 3 + 1] = y; worldRoi[i * 3 + 2] = z;
        const float rx = x * std::cos(rotation) - y * std::sin(rotation);
        const float ry = x * std::sin(rotation) + y * std::cos(rotation);
        const float X = rx + trueT[0], Y = ry + trueT[1], Z = z + trueT[2];
        pixels[i * 2] = k.fx * X / Z + k.cx;
        pixels[i * 2 + 1] = k.fy * Y / Z + k.cy;
    }
    const HandPlacement placement = placeHand(worldRoi, rotation, pixels, k);
    CHECK(placement.ok);
    CHECK(std::fabs(placement.translation[0] - trueT[0]) < 1e-3f);
    CHECK(std::fabs(placement.translation[1] - trueT[1]) < 1e-3f);
    CHECK(std::fabs(placement.translation[2] - trueT[2]) < 1e-3f);

    // a hand twice as big as the model assumes looks twice as close/big: scaling the model by the scale factor
    // must scale the recovered translation by the same factor
    std::array<float, 63> bigWorld = worldRoi;
    for (float& v : bigWorld) v *= 1.2f;
    const HandPlacement big = placeHand(bigWorld, rotation, pixels, k);
    CHECK(big.ok);
    CHECK(std::fabs(big.translation[2] / placement.translation[2] - 1.2f) < 1e-3f);

    // --- ROI from landmarks of a vertical hand: no rotation expected ---
    HandRegion hand;
    for (int i = 0; i < kNumLandmarks; ++i) {
        hand.landmarks[i * 2] = 300.0f + (i % 5) * 6.0f;
        hand.landmarks[i * 2 + 1] = 400.0f - i * 8.0f;
    }
    hand.landmarks[0] = 320.0f; hand.landmarks[1] = 420.0f;        // wrist
    hand.landmarks[5 * 2] = 305.0f; hand.landmarks[5 * 2 + 1] = 340.0f;
    hand.landmarks[9 * 2] = 320.0f; hand.landmarks[9 * 2 + 1] = 335.0f;
    hand.landmarks[13 * 2] = 335.0f; hand.landmarks[13 * 2 + 1] = 340.0f;
    const HandRegion next = roiFromLandmarks(hand);
    CHECK(std::fabs(next.rotation) < 0.1f);
    CHECK(next.rectSize > 50.0f);

    // --- Pacing: idle search is slow, tracking (and the check for a second hand while one is tracked) is not ---
    CHECK(minCycleMs(false, false, 0, 200) == 200.0);  // no hand: search at most every 200 ms
    CHECK(minCycleMs(false, false, 3, 200) == 500.0);  // hot: search slower
    CHECK(minCycleMs(true, true, 0, 200) == 0.0);      // tracking from the previous landmarks
    CHECK(minCycleMs(false, true, 0, 200) == 0.0);     // second-hand check while a hand is tracked: tracking pace
    CHECK(minCycleMs(false, true, 2, 200) == 66.0);    // ... and the tracking limit when hot
    CHECK(minCycleMs(true, true, 3, 200) == 150.0);

    // --- Recovery after losing a tracked hand: search at the tracking pace, not the idle search pace ---
    CHECK(minCycleMs(false, false, 0, 200, true) == 0.0);
    CHECK(minCycleMs(false, false, 2, 200, true) == 66.0);  // still the tracking limit when hot
    CHECK(minCycleMs(false, false, 0, 200, false) == 200.0);

    // --- Recovery crop: a square around the last hand region (square-image pixels of a 640 x 360 frame, pad 140) ---
    {
        const auto crop = recoveryCrop(500.0f, 300.0f, 120.0f, 640, 360);  // 1.6 x the region, inside the image
        CHECK(std::fabs(crop[0] - 404.0f) < 1e-3f && std::fabs(crop[1] - 204.0f) < 1e-3f && std::fabs(crop[2] - 192.0f) < 1e-3f);
        const auto edge = recoveryCrop(620.0f, 160.0f, 200.0f, 640, 360);   // pushed back inside the image
        CHECK(std::fabs(edge[0] - 320.0f) < 1e-3f && std::fabs(edge[1] - 140.0f) < 1e-3f && std::fabs(edge[2] - 320.0f) < 1e-3f);
        const auto big = recoveryCrop(320.0f, 320.0f, 400.0f, 640, 360);    // never larger than the short side
        CHECK(std::fabs(big[2] - 360.0f) < 1e-3f);
        const auto small = recoveryCrop(320.0f, 320.0f, 40.0f, 640, 360);   // at least the palm model's input size
        CHECK(std::fabs(small[2] - 128.0f) < 1e-3f);
    }

    // --- Handedness average: start again only when the hands change, not on every second-hand check ---
    CHECK(!restartHandednessAverage(1, 1, false));  // second-hand check found nothing: same tracked hand
    CHECK(!restartHandednessAverage(2, 2, false));
    CHECK(restartHandednessAverage(0, 1, true));    // a hand was found
    CHECK(restartHandednessAverage(1, 2, false));   // a second hand was added
    CHECK(restartHandednessAverage(2, 1, false));   // a hand was lost
    CHECK(restartHandednessAverage(1, 1, true));    // the tracked hand was replaced by a new detection

    std::cout << "Hand tracking unit tests passed" << std::endl;
    return 0;
}
