// Unit tests for the pure skeleton tracking algorithms (no camera needed).
#include "../include/spectacularAI/unity/skeleton_tracking.hpp"

#include <cmath>
#include <iostream>
#include <vector>

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK failed: " #condition " (line " << __LINE__ << ")" << std::endl; \
            return 1; \
        } \
    } while (0)

namespace {

bool near(float a, float b, float tolerance = 1e-4f) { return std::fabs(a - b) < tolerance; }

bool sameCrop(const saiSkeletonTracking::SkeletonCrop& a, const saiSkeletonTracking::SkeletonCrop& b) {
    return near(a.x, b.x, 1e-3f) && near(a.y, b.y, 1e-3f) && near(a.size, b.size, 1e-3f);
}

// A result with the given joint in image pixels (640 x 360) and score
void setJoint(saiSkeletonTracking::SkeletonResult& r, int joint, float px, float py, float score) {
    r.joints[joint * 3] = px / 640.0f;
    r.joints[joint * 3 + 1] = py / 360.0f;
    r.joints[joint * 3 + 2] = score;
}

}

int main() {
    using namespace saiSkeletonTracking;
    const int W = 640, H = 360;

    // --- initial crop: the whole frame letterboxed into a square ---
    const SkeletonCrop initial = initialSkeletonCrop(W, H);
    CHECK(sameCrop(initial, SkeletonCrop{0.0f, -140.0f, 640.0f}));

    // --- decode: crop coordinates back to the normalised image ---
    {
        std::vector<float> raw(kNumSkeletonJoints * 3, 0.0f);
        raw[0] = 0.5f;   // y
        raw[1] = 0.25f;  // x
        raw[2] = 0.9f;   // score
        const SkeletonResult r = decodeSkeleton(raw, SkeletonCrop{100.0f, 50.0f, 200.0f}, W, H);
        CHECK(near(r.joints[0], (100.0f + 50.0f) / 640.0f));
        CHECK(near(r.joints[1], (50.0f + 100.0f) / 360.0f));
        CHECK(near(r.joints[2], 0.9f));
        CHECK(!r.personFound);
    }

    // --- torso visibility ---
    {
        SkeletonResult r;
        setJoint(r, LeftShoulder, 300, 150, 0.5f);
        setJoint(r, RightHip, 310, 200, 0.2f);
        CHECK(torsoVisible(r));
        setJoint(r, RightHip, 310, 200, 0.1f);
        CHECK(!torsoVisible(r));
    }

    // --- next crop: no torso -> initial crop ---
    {
        SkeletonResult r;
        setJoint(r, Nose, 320, 100, 0.9f);
        CHECK(sameCrop(nextSkeletonCrop(r, W, H), initial));
    }

    // --- next crop: small person centred at (320, 180) ---
    {
        SkeletonResult r;
        // hip midpoint (320, 180); shoulders and hips at most 20 px from it
        setJoint(r, LeftHip, 300, 180, 0.9f);
        setJoint(r, RightHip, 340, 180, 0.9f);
        setJoint(r, LeftShoulder, 300, 160, 0.9f);
        setJoint(r, RightShoulder, 340, 200, 0.9f);
        setJoint(r, Nose, 320, 120, 0.9f);       // body range 60 px
        setJoint(r, LeftAnkle, 300, 240, 0.9f);  // body range 60 px
        setJoint(r, RightKnee, 380, 200, 0.1f);  // too low a score, ignored
        // torso range 20 px -> x1.9 = 38; body range 60 -> x1.2 = 72
        CHECK(sameCrop(nextSkeletonCrop(r, W, H), SkeletonCrop{248.0f, 108.0f, 144.0f}));
    }

    // --- next crop: a big person near the left edge (half size 600 > 640 / 2) -> initial crop ---
    {
        SkeletonResult r;
        setJoint(r, LeftShoulder, 30, 100, 0.9f);
        setJoint(r, RightShoulder, 50, 100, 0.9f);
        setJoint(r, LeftHip, 30, 200, 0.9f);
        setJoint(r, RightHip, 50, 200, 0.9f);
        setJoint(r, RightAnkle, 639, 359, 0.9f);
        CHECK(sameCrop(nextSkeletonCrop(r, W, H), initial));
    }

    // --- network input: padding is zero, planes are RGB or BGR ---
    {
        const int w = 4, h = 2;
        std::vector<std::uint8_t> image(static_cast<std::size_t>(w) * h * 3);
        for (int i = 0; i < w * h; ++i) {
            image[i] = 10;               // R plane
            image[w * h + i] = 20;       // G plane
            image[2 * w * h + i] = 30;   // B plane
        }
        const SkeletonCrop crop{0.0f, -1.0f, 4.0f};
        const int s = kSkeletonInputSize;
        const auto at = [s](const std::vector<std::uint8_t>& out, int plane, int row, int column) {
            return out[(static_cast<std::size_t>(plane) * s + row) * s + column];
        };
        std::vector<std::uint8_t> out;
        makeSkeletonInput(image.data(), w, h, crop, out, false);
        CHECK(out.size() == static_cast<std::size_t>(s) * s * 3);
        CHECK(at(out, 0, 96, 96) == 10);
        CHECK(at(out, 1, 96, 96) == 20);
        CHECK(at(out, 2, 96, 96) == 30);
        CHECK(at(out, 0, 2, 96) == 0);    // above the image
        CHECK(at(out, 2, 189, 96) == 0);  // below the image
        makeSkeletonInput(image.data(), w, h, crop, out, true);
        CHECK(at(out, 0, 96, 96) == 30);
        CHECK(at(out, 2, 96, 96) == 10);
    }

    std::cout << "Skeleton tracking unit tests passed" << std::endl;
    return 0;
}
