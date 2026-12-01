#include "../include/spectacularAI/unity/skeleton_tracking.hpp"

#include <algorithm>
#include <cmath>

namespace saiSkeletonTracking {

SkeletonCrop initialSkeletonCrop(int width, int height) {
    const float side = static_cast<float>(std::max(width, height));
    return SkeletonCrop{(width - side) * 0.5f, (height - side) * 0.5f, side};
}

void makeSkeletonInput(const std::uint8_t* planarRgb, int width, int height, const SkeletonCrop& crop,
        std::vector<std::uint8_t>& out, bool bgr) {
    constexpr int size = kSkeletonInputSize;
    out.assign(static_cast<std::size_t>(size) * size * 3, 0);
    const std::size_t planeSize = static_cast<std::size_t>(width) * height;
    const float scale = crop.size / size;
    for (int y = 0; y < size; ++y) {
        const int sy = static_cast<int>(std::floor(crop.y + (y + 0.5f) * scale));
        if (sy < 0 || sy >= height) continue;
        for (int x = 0; x < size; ++x) {
            const int sx = static_cast<int>(std::floor(crop.x + (x + 0.5f) * scale));
            if (sx < 0 || sx >= width) continue;
            const std::size_t source = static_cast<std::size_t>(sy) * width + sx;
            const std::size_t target = static_cast<std::size_t>(y) * size + x;
            for (int plane = 0; plane < 3; ++plane) {
                const int sourcePlane = bgr ? 2 - plane : plane;
                out[static_cast<std::size_t>(plane) * size * size + target] = planarRgb[sourcePlane * planeSize + source];
            }
        }
    }
}

SkeletonResult decodeSkeleton(const std::vector<float>& raw, const SkeletonCrop& crop, int width, int height) {
    SkeletonResult result;
    result.crop = crop;
    for (int joint = 0; joint < kNumSkeletonJoints && joint * 3 + 2 < static_cast<int>(raw.size()); ++joint) {
        const float y = raw[joint * 3];
        const float x = raw[joint * 3 + 1];
        result.joints[joint * 3] = (crop.x + x * crop.size) / width;
        result.joints[joint * 3 + 1] = (crop.y + y * crop.size) / height;
        result.joints[joint * 3 + 2] = raw[joint * 3 + 2];
    }
    const int torso[4] = {LeftShoulder, RightShoulder, LeftHip, RightHip};
    float sum = 0.0f;
    for (int joint : torso) sum += result.joints[joint * 3 + 2];
    result.torsoScore = sum / 4.0f;
    result.personFound = torsoVisible(result);
    return result;
}

bool torsoVisible(const SkeletonResult& result) {
    const auto score = [&result](int joint) { return result.joints[joint * 3 + 2]; };
    return (score(LeftHip) >= kMinJointScore || score(RightHip) >= kMinJointScore) &&
        (score(LeftShoulder) >= kMinJointScore || score(RightShoulder) >= kMinJointScore);
}

SkeletonCrop nextSkeletonCrop(const SkeletonResult& result, int width, int height) {
    if (!torsoVisible(result)) return initialSkeletonCrop(width, height);
    const auto px = [&](int joint) { return result.joints[joint * 3] * width; };
    const auto py = [&](int joint) { return result.joints[joint * 3 + 1] * height; };
    const float centerX = (px(LeftHip) + px(RightHip)) * 0.5f;
    const float centerY = (py(LeftHip) + py(RightHip)) * 0.5f;

    float torsoX = 0.0f, torsoY = 0.0f, bodyX = 0.0f, bodyY = 0.0f;
    for (int joint : {LeftShoulder, RightShoulder, LeftHip, RightHip}) {
        torsoX = std::max(torsoX, std::fabs(centerX - px(joint)));
        torsoY = std::max(torsoY, std::fabs(centerY - py(joint)));
    }
    for (int joint = 0; joint < kNumSkeletonJoints; ++joint) {
        if (result.joints[joint * 3 + 2] < kMinJointScore) continue;
        bodyX = std::max(bodyX, std::fabs(centerX - px(joint)));
        bodyY = std::max(bodyY, std::fabs(centerY - py(joint)));
    }

    float half = std::max({torsoX * 1.9f, torsoY * 1.9f, bodyX * 1.2f, bodyY * 1.2f});
    half = std::min(half, std::max({centerX, width - centerX, centerY, height - centerY}));
    if (half > std::max(width, height) * 0.5f) return initialSkeletonCrop(width, height);
    return SkeletonCrop{centerX - half, centerY - half, 2.0f * half};
}

}
