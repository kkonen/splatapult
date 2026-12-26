#pragma once

#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

#include "PoseRenderer.h"
#include "XtionCamera.h"

// Real-time 3D human pose estimator operating directly on a 16-bit depth image
// from a horizontally mounted ASUS Xtion Pro (or the built-in mockup depth stream).
//
// Coordinate convention matches XtionCamera back-projection (camera space, millimeters):
//   +X = right, +Y = down (gravity), +Z = forward.
// Outputs the standard 15-joint NiTE2-compatible skeleton directly consumable by PoseRenderer.
class DepthPoseDetector
{
public:
    struct Result
    {
        bool detected = false;
        std::vector<glm::vec3> jointsCamMm; // 15 joints in camera space (mm)
        std::vector<PoseRenderer::Bone> bones;
        glm::vec3 centroidMm = glm::vec3(0.0f);
        float personHeightMm = 0.0f;
    };

    DepthPoseDetector();

    // Runs depth segmentation + 15-joint estimation on a 16-bit mm depth frame.
    // Returns true if a person skeleton is currently tracked (including brief smoothing hold).
    bool Detect(const XtionCamera::DepthFrame& frame,
                const XtionCamera::DepthIntrinsics& intrinsics,
                Result& outResult);

    void Reset();

    void SetSmoothingAlpha(float alpha) { smoothingAlpha = alpha; }
    float GetSmoothingAlpha() const { return smoothingAlpha; }

    static const std::vector<PoseRenderer::Bone>& GetStandardBones();

private:
    bool hasSmoothedJoints = false;
    std::vector<glm::vec3> smoothedJointsMm;
    int missedFrames = 0;
    float smoothingAlpha = 0.45f;
};
