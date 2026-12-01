#pragma once

// Skeleton tracking algorithms (MoveNet SinglePose Lightning, one person, 17 joints).
//
// Pure algorithms with no DepthAI dependency so that they can be unit tested: crop region tracking, network input
// and output decoding. The crop region logic is Google's MoveNet "determine_crop_region", as used by the host mode of
// https://github.com/geaxgx/depthai_movenet
//
// Coordinates: crops are squares in colour image pixels (they may extend outside the image, padded with zeros);
// joints are returned normalised to the colour image (0..1, y down). Left/right are the person's own.

#include <array>
#include <cstdint>
#include <vector>

namespace saiSkeletonTracking {

constexpr int kSkeletonInputSize = 192;
constexpr int kNumSkeletonJoints = 17;
// Joints with a lower score are not used for the crop region
constexpr float kMinJointScore = 0.2f;

/** MoveNet joint order (0..16) */
enum SkeletonJoint {
    Nose, LeftEye, RightEye, LeftEar, RightEar, LeftShoulder, RightShoulder, LeftElbow, RightElbow,
    LeftWrist, RightWrist, LeftHip, RightHip, LeftKnee, RightKnee, LeftAnkle, RightAnkle
};

/** Square region of the colour image the network looks at, in pixels. May extend outside the image. */
struct SkeletonCrop {
    float x = 0.0f;
    float y = 0.0f;
    float size = 0.0f;
};

struct SkeletonResult {
    bool personFound = false;
    float torsoScore = 0.0f;  // mean score of the shoulders and hips
    SkeletonCrop crop;        // the crop this result was computed on
    // 17 x (x, y normalised to the colour image, score)
    std::array<float, kNumSkeletonJoints * 3> joints{};
};

/** The whole image letterboxed into a square: used at the start and whenever the person is lost */
SkeletonCrop initialSkeletonCrop(int width, int height);

/**
 * Network input: the crop of the planar RGB image resized (nearest neighbour) to a planar 3 x 192 x 192 image.
 * Pixels outside the image are 0. bgr = true swaps the first and the last plane.
 */
void makeSkeletonInput(const std::uint8_t* planarRgb, int width, int height, const SkeletonCrop& crop,
    std::vector<std::uint8_t>& out, bool bgr);

/** raw = the network output, 17 x (y, x, score) normalised to the crop */
SkeletonResult decodeSkeleton(const std::vector<float>& raw, const SkeletonCrop& crop, int width, int height);

/** At least one shoulder and one hip have a score >= kMinJointScore */
bool torsoVisible(const SkeletonResult& result);

/** Crop for the next frame: around the person, or the initial crop when the person is lost or too big */
SkeletonCrop nextSkeletonCrop(const SkeletonResult& result, int width, int height);

}
