#include "DepthPoseDetector.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace
{
enum JointId : uint32_t
{
    HEAD = 0,
    NECK = 1,
    LEFT_SHOULDER = 2,
    RIGHT_SHOULDER = 3,
    LEFT_ELBOW = 4,
    RIGHT_ELBOW = 5,
    LEFT_HAND = 6,
    RIGHT_HAND = 7,
    TORSO = 8,
    LEFT_HIP = 9,
    RIGHT_HIP = 10,
    LEFT_KNEE = 11,
    RIGHT_KNEE = 12,
    LEFT_FOOT = 13,
    RIGHT_FOOT = 14,
    NUM_JOINTS = 15
};

struct Pt3
{
    float x, y, z;
};

glm::vec3 ComputeCentroid(const std::vector<Pt3>& pts, const glm::vec3& fallback)
{
    if (pts.empty())
    {
        return fallback;
    }
    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (const Pt3& p : pts)
    {
        sx += p.x;
        sy += p.y;
        sz += p.z;
    }
    const double inv = 1.0 / static_cast<double>(pts.size());
    return glm::vec3(static_cast<float>(sx * inv),
                     static_cast<float>(sy * inv),
                     static_cast<float>(sz * inv));
}

float ComputeMedianZ(std::vector<float>& zs, float fallback)
{
    if (zs.empty())
    {
        return fallback;
    }
    const size_t mid = zs.size() / 2;
    std::nth_element(zs.begin(), zs.begin() + mid, zs.end());
    return zs[mid];
}
} // namespace

DepthPoseDetector::DepthPoseDetector() = default;

void DepthPoseDetector::Reset()
{
    hasSmoothedJoints = false;
    smoothedJointsMm.clear();
    missedFrames = 0;
}

const std::vector<PoseRenderer::Bone>& DepthPoseDetector::GetStandardBones()
{
    static const std::vector<PoseRenderer::Bone> BONES = {
        { HEAD, NECK },
        { NECK, LEFT_SHOULDER },
        { NECK, RIGHT_SHOULDER },
        { LEFT_SHOULDER, LEFT_ELBOW },
        { LEFT_ELBOW, LEFT_HAND },
        { RIGHT_SHOULDER, RIGHT_ELBOW },
        { RIGHT_ELBOW, RIGHT_HAND },
        { LEFT_SHOULDER, TORSO },
        { RIGHT_SHOULDER, TORSO },
        { NECK, TORSO },
        { TORSO, LEFT_HIP },
        { TORSO, RIGHT_HIP },
        { LEFT_HIP, RIGHT_HIP },
        { LEFT_HIP, LEFT_KNEE },
        { LEFT_KNEE, LEFT_FOOT },
        { RIGHT_HIP, RIGHT_KNEE },
        { RIGHT_KNEE, RIGHT_FOOT }
    };
    return BONES;
}

bool DepthPoseDetector::Detect(const XtionCamera::DepthFrame& frame,
                               const XtionCamera::DepthIntrinsics& intrinsics,
                               Result& outResult)
{
    outResult.detected = false;
    outResult.bones = GetStandardBones();

    if (frame.width <= 0 || frame.height <= 0 ||
        frame.data.size() < static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height))
    {
        return false;
    }

    // 1. Downsample to ~160x120 for fast real-time segmentation (<2ms/frame)
    constexpr int STRIDE = 4;
    const int gw = frame.width / STRIDE;
    const int gh = frame.height / STRIDE;
    if (gw < 16 || gh < 16)
    {
        return false;
    }

    const float invFx = 1.0f / std::max(intrinsics.fx, 1.0f);
    const float invFy = 1.0f / std::max(intrinsics.fy, 1.0f);

    constexpr float MIN_DEPTH_MM = 500.0f;
    constexpr float MAX_DEPTH_MM = 4200.0f;

    const size_t gridCount = static_cast<size_t>(gw) * static_cast<size_t>(gh);
    std::vector<uint16_t> gridD(gridCount, 0);
    std::vector<Pt3> gridP(gridCount, {0.0f, 0.0f, 0.0f});

    // Horizontal-camera floor estimator: histogram of Y (mm, +Y down) in lower 45% of image
    constexpr int FLOOR_BIN_MM = 40;
    constexpr int FLOOR_Y_MIN = 200;
    constexpr int FLOOR_Y_MAX = 2200;
    constexpr int NUM_FLOOR_BINS = (FLOOR_Y_MAX - FLOOR_Y_MIN) / FLOOR_BIN_MM;
    int floorHist[NUM_FLOOR_BINS] = {};
    int lowerValidCount = 0;

    for (int gy = 0; gy < gh; ++gy)
    {
        const int v = gy * STRIDE + STRIDE / 2;
        const uint16_t* srcRow = frame.data.data() + static_cast<size_t>(v) * frame.width;
        for (int gx = 0; gx < gw; ++gx)
        {
            const int u = gx * STRIDE + STRIDE / 2;
            const uint16_t d = srcRow[u];
            if (d < static_cast<uint16_t>(MIN_DEPTH_MM) || d > static_cast<uint16_t>(MAX_DEPTH_MM))
            {
                continue;
            }
            const float z = static_cast<float>(d);
            const float x = (static_cast<float>(u) - intrinsics.cx) * z * invFx;
            const float y = (static_cast<float>(v) - intrinsics.cy) * z * invFy;

            const size_t idx = static_cast<size_t>(gy) * gw + gx;
            gridD[idx] = d;
            gridP[idx] = {x, y, z};

            if (gy >= (gh * 55) / 100)
            {
                ++lowerValidCount;
                const int bin = (static_cast<int>(y) - FLOOR_Y_MIN) / FLOOR_BIN_MM;
                if (bin >= 0 && bin < NUM_FLOOR_BINS)
                {
                    ++floorHist[bin];
                }
            }
        }
    }

    // Detect dominant horizontal floor plane (if present)
    bool hasFloor = false;
    float floorYmm = 1e6f;
    if (lowerValidCount > 80)
    {
        int bestBin = -1;
        int bestCount = 0;
        for (int b = 0; b < NUM_FLOOR_BINS; ++b)
        {
            int c = floorHist[b];
            if (b > 0) c += floorHist[b - 1] / 2;
            if (b + 1 < NUM_FLOOR_BINS) c += floorHist[b + 1] / 2;
            if (c > bestCount)
            {
                bestCount = c;
                bestBin = b;
            }
        }
        // Floor plane typically accounts for a strong horizontal band in the lower frame
        if (bestBin >= 0 && bestCount > std::max(60, lowerValidCount / 6))
        {
            hasFloor = true;
            floorYmm = static_cast<float>(FLOOR_Y_MIN + bestBin * FLOOR_BIN_MM + FLOOR_BIN_MM / 2);
        }
    }

    // 2. Depth-connected component labeling (CCL) on non-floor pixels
    std::vector<int32_t> labels(gridCount, -1);
    std::vector<int> bfsQueue;
    bfsQueue.reserve(gridCount);

    struct Component
    {
        int id = -1;
        int count = 0;
        float minX = 1e9f, maxX = -1e9f;
        float minY = 1e9f, maxY = -1e9f;
        float minZ = 1e9f, maxZ = -1e9f;
        double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
        bool touchesLeft = false;
        bool touchesRight = false;
    };

    std::vector<Component> comps;
    constexpr float DEPTH_JUMP_MM = 120.0f;
    const float floorCutY = hasFloor ? (floorYmm - 45.0f) : 1e9f;

    auto isCandidatePixel = [&](size_t idx) -> bool
    {
        if (gridD[idx] == 0) return false;
        if (hasFloor && gridP[idx].y >= floorCutY) return false;
        return true;
    };

    for (int gy = 0; gy < gh; ++gy)
    {
        for (int gx = 0; gx < gw; ++gx)
        {
            const size_t startIdx = static_cast<size_t>(gy) * gw + gx;
            if (labels[startIdx] >= 0 || !isCandidatePixel(startIdx))
            {
                continue;
            }

            const int compId = static_cast<int>(comps.size());
            Component comp;
            comp.id = compId;

            bfsQueue.clear();
            bfsQueue.push_back(static_cast<int>(startIdx));
            labels[startIdx] = compId;

            size_t qHead = 0;
            while (qHead < bfsQueue.size())
            {
                const int cur = bfsQueue[qHead++];
                const int cx = cur % gw;
                const int cy = cur / gw;
                const Pt3& p = gridP[cur];

                comp.count++;
                comp.minX = std::min(comp.minX, p.x);
                comp.maxX = std::max(comp.maxX, p.x);
                comp.minY = std::min(comp.minY, p.y);
                comp.maxY = std::max(comp.maxY, p.y);
                comp.minZ = std::min(comp.minZ, p.z);
                comp.maxZ = std::max(comp.maxZ, p.z);
                comp.sumX += p.x;
                comp.sumY += p.y;
                comp.sumZ += p.z;
                if (cx <= 2) comp.touchesLeft = true;
                if (cx >= gw - 3) comp.touchesRight = true;

                const int dx4[4] = {-1, 1, 0, 0};
                const int dy4[4] = {0, 0, -1, 1};
                for (int k = 0; k < 4; ++k)
                {
                    const int nx = cx + dx4[k];
                    const int ny = cy + dy4[k];
                    if (nx < 0 || nx >= gw || ny < 0 || ny >= gh) continue;
                    const size_t nIdx = static_cast<size_t>(ny) * gw + nx;
                    if (labels[nIdx] >= 0 || !isCandidatePixel(nIdx)) continue;
                    if (std::fabs(gridP[nIdx].z - p.z) <= DEPTH_JUMP_MM)
                    {
                        labels[nIdx] = compId;
                        bfsQueue.push_back(static_cast<int>(nIdx));
                    }
                }
            }

            comps.push_back(comp);
        }
    }

    // 3. Pick best foreground human candidate component
    int bestCompId = -1;
    float bestScore = -1e9f;
    for (const Component& c : comps)
    {
        if (c.count < 75) continue;

        const float widthMm = c.maxX - c.minX;
        const float heightMm = c.maxY - c.minY;
        const float depthSpanMm = c.maxZ - c.minZ;
        const float meanX = static_cast<float>(c.sumX / c.count);
        const float meanZ = static_cast<float>(c.sumZ / c.count);

        // Reject room walls, wide background slabs, and tiny clutter
        if (c.touchesLeft && c.touchesRight) continue;
        if (widthMm > 2100.0f || widthMm < 220.0f) continue;
        if (heightMm < 580.0f || heightMm > 2350.0f) continue;
        if (heightMm < widthMm * 0.45f) continue; // humans are taller than wide (even with arms outstretched)
        if (depthSpanMm > 1400.0f) continue;

        // Prefer closer, centered, human-proportioned foreground silhouettes
        const float centerPenalty = std::fabs(meanX) * 0.0004f;
        const float depthScore = (3800.0f - meanZ) * 0.0005f;
        const float heightBonus = std::clamp(heightMm / 1650.0f, 0.3f, 1.25f);
        const float areaScore = std::min(static_cast<float>(c.count) / 600.0f, 2.0f);
        const float score = areaScore + heightBonus * 1.4f + depthScore - centerPenalty;

        if (score > bestScore)
        {
            bestScore = score;
            bestCompId = c.id;
        }
    }

    if (bestCompId < 0)
    {
        // Hold last valid pose briefly (~10 frames @ 30fps) to avoid flicker on brief occlusion
        ++missedFrames;
        if (hasSmoothedJoints && missedFrames <= 10)
        {
            outResult.detected = true;
            outResult.jointsCamMm = smoothedJointsMm;
            return true;
        }
        hasSmoothedJoints = false;
        return false;
    }

    missedFrames = 0;

    // Gather all 3D points belonging to the selected human component
    // (also include pixels just above floorYmm right beneath the person's legs so feet reach the floor!)
    const Component& person = comps[bestCompId];
    std::vector<Pt3> personPts;
    personPts.reserve(static_cast<size_t>(person.count) + 128);
    float topY = 1e9f, botY = -1e9f;

    for (size_t i = 0; i < gridCount; ++i)
    {
        if (labels[i] == bestCompId)
        {
            const Pt3& p = gridP[i];
            personPts.push_back(p);
            topY = std::min(topY, p.y);
            botY = std::max(botY, p.y);
        }
    }

    // Re-include feet pixels in the narrow band just above the floor beneath the person
    if (hasFloor)
    {
        for (size_t i = 0; i < gridCount; ++i)
        {
            if (labels[i] == -1 && gridD[i] > 0)
            {
                const Pt3& p = gridP[i];
                if (p.y >= floorCutY && p.y <= floorYmm - 12.0f &&
                    p.x >= person.minX - 60.0f && p.x <= person.maxX + 60.0f &&
                    p.z >= person.minZ - 120.0f && p.z <= person.maxZ + 120.0f)
                {
                    personPts.push_back(p);
                    botY = std::max(botY, p.y);
                }
            }
        }
    }

    const float H = std::max(botY - topY, 600.0f);
    const bool isFullBody = (H >= 1150.0f);
    const float bodyH = isFullBody ? H : std::max(H * 1.75f, 1550.0f);

    // 4. Anatomical 15-joint estimation along vertical +Y slices
    auto slicePts = [&](float fracMin, float fracMax, float xCenter, float maxAbsDx) -> std::vector<Pt3>
    {
        const float y0 = topY + fracMin * bodyH;
        const float y1 = topY + fracMax * bodyH;
        std::vector<Pt3> out;
        for (const Pt3& p : personPts)
        {
            if (p.y >= y0 && p.y <= y1)
            {
                if (maxAbsDx <= 0.0f || std::fabs(p.x - xCenter) <= maxAbsDx)
                {
                    out.push_back(p);
                }
            }
        }
        return out;
    };

    const float personMeanX = static_cast<float>(person.sumX / person.count);
    const float personMeanZ = static_cast<float>(person.sumZ / person.count);

    // Head (top 0%..13%)
    std::vector<Pt3> headPts = slicePts(0.00f, 0.13f, personMeanX, 260.0f);
    if (headPts.empty()) headPts = slicePts(0.00f, 0.16f, 0.0f, 0.0f);
    glm::vec3 jHead = ComputeCentroid(headPts, glm::vec3(personMeanX, topY + 0.07f * bodyH, personMeanZ));

    // Neck (13%..21%)
    std::vector<Pt3> neckPts = slicePts(0.13f, 0.21f, jHead.x, 220.0f);
    glm::vec3 jNeck = ComputeCentroid(neckPts, glm::vec3(jHead.x, topY + 0.17f * bodyH, jHead.z));

    // Torso core (23%..50% within central trunk)
    std::vector<Pt3> torsoPts = slicePts(0.23f, 0.50f, jNeck.x, 240.0f);
    glm::vec3 jTorso = ComputeCentroid(torsoPts, glm::vec3(jNeck.x, topY + 0.36f * bodyH, jNeck.z));

    std::vector<float> torsoZs;
    torsoZs.reserve(torsoPts.size());
    for (const Pt3& p : torsoPts) torsoZs.push_back(p.z);
    const float trunkZ = ComputeMedianZ(torsoZs, jTorso.z);
    jTorso.z = trunkZ;

    // Shoulders (18%..27%, constrained anatomically to [140, 240] mm from trunk center)
    const float shoulderY = topY + 0.21f * bodyH;
    std::vector<Pt3> shSlice = slicePts(0.17f, 0.27f, jTorso.x, 280.0f);
    float minShX = jTorso.x - 180.0f;
    float maxShX = jTorso.x + 180.0f;
    std::vector<float> lShZs, rShZs;
    if (!shSlice.empty())
    {
        float rawMin = jTorso.x, rawMax = jTorso.x;
        for (const Pt3& p : shSlice)
        {
            rawMin = std::min(rawMin, p.x);
            rawMax = std::max(rawMax, p.x);
            if (p.x < jTorso.x - 90.0f) lShZs.push_back(p.z);
            if (p.x > jTorso.x + 90.0f) rShZs.push_back(p.z);
        }
        minShX = jTorso.x - std::clamp(jTorso.x - rawMin, 140.0f, 235.0f);
        maxShX = jTorso.x + std::clamp(rawMax - jTorso.x, 140.0f, 235.0f);
    }
    glm::vec3 jLShoulder(minShX, shoulderY, ComputeMedianZ(lShZs, trunkZ));
    glm::vec3 jRShoulder(maxShX, shoulderY, ComputeMedianZ(rShZs, trunkZ));

    // Pelvis / Hips (48%..58%)
    const float hipY = topY + 0.52f * bodyH;
    std::vector<Pt3> hipSlice = slicePts(0.47f, 0.58f, jTorso.x, 260.0f);
    glm::vec3 pelvisCenter = ComputeCentroid(hipSlice, glm::vec3(jTorso.x, hipY, trunkZ));
    float hipHalfW = 125.0f;
    if (!hipSlice.empty())
    {
        float hMin = pelvisCenter.x, hMax = pelvisCenter.x;
        for (const Pt3& p : hipSlice)
        {
            hMin = std::min(hMin, p.x);
            hMax = std::max(hMax, p.x);
        }
        hipHalfW = std::clamp((hMax - hMin) * 0.36f, 95.0f, 165.0f);
    }
    glm::vec3 jLHip(pelvisCenter.x - hipHalfW, hipY, pelvisCenter.z);
    glm::vec3 jRHip(pelvisCenter.x + hipHalfW, hipY, pelvisCenter.z);

    // Arms (left & right): find extremal hand + midpoint elbow from non-trunk arm pixels
    auto estimateArm = [&](const glm::vec3& shoulder, float sideSign,
                           glm::vec3& outElbow, glm::vec3& outHand)
    {
        std::vector<Pt3> armPts;
        const float maxArmY = hipY + 180.0f;
        for (const Pt3& p : personPts)
        {
            if (p.y > maxArmY) continue;
            // Pixels extending outward past the shoulder on this side (or above neck on this side)
            const float outward = (p.x - shoulder.x) * sideSign;
            if (outward > 25.0f)
            {
                armPts.push_back(p);
            }
        }

        if (armPts.size() < 8)
        {
            // Arm tucked along side of torso -> natural resting fallback
            outElbow = shoulder + glm::vec3(sideSign * 55.0f, 255.0f, -20.0f);
            outHand  = shoulder + glm::vec3(sideSign * 75.0f, 490.0f, -45.0f);
            return;
        }

        // Find farthest cluster of pixels from shoulder -> Hand
        float maxDistSq = -1.0f;
        Pt3 farthest = armPts[0];
        for (const Pt3& p : armPts)
        {
            const float dx = p.x - shoulder.x;
            const float dy = p.y - shoulder.y;
            const float dz = p.z - shoulder.z;
            const float d2 = dx * dx + dy * dy + dz * dz;
            if (d2 > maxDistSq)
            {
                maxDistSq = d2;
                farthest = p;
            }
        }

        // Average pixels within 85 mm of the farthest point for a stable hand position
        std::vector<Pt3> handCluster;
        for (const Pt3& p : armPts)
        {
            const float dx = p.x - farthest.x;
            const float dy = p.y - farthest.y;
            const float dz = p.z - farthest.z;
            if (dx * dx + dy * dy + dz * dz <= 85.0f * 85.0f)
            {
                handCluster.push_back(p);
            }
        }
        outHand = ComputeCentroid(handCluster, glm::vec3(farthest.x, farthest.y, farthest.z));

        // Clamp hand to anatomically plausible reach (<= 780 mm from shoulder)
        glm::vec3 shToHand = outHand - shoulder;
        const float reach = glm::length(shToHand);
        if (reach > 780.0f)
        {
            outHand = shoulder + shToHand * (780.0f / reach);
            shToHand = outHand - shoulder;
        }

        // Elbow: centroid of arm pixels located between 35%..65% of reach from shoulder
        const float rMin = reach * 0.32f;
        const float rMax = reach * 0.65f;
        std::vector<Pt3> elbowPts;
        for (const Pt3& p : armPts)
        {
            const float d = glm::length(glm::vec3(p.x, p.y, p.z) - shoulder);
            if (d >= rMin && d <= rMax)
            {
                elbowPts.push_back(p);
            }
        }
        outElbow = ComputeCentroid(elbowPts, shoulder + shToHand * 0.48f + glm::vec3(0.0f, 35.0f, 0.0f));
    };

    glm::vec3 jLElbow, jLHand, jRElbow, jRHand;
    estimateArm(jLShoulder, -1.0f, jLElbow, jLHand);
    estimateArm(jRShoulder,  1.0f, jRElbow, jRHand);

    // Legs (knees & feet): split pixels below hipY into left/right legs
    glm::vec3 jLKnee = jLHip + glm::vec3(-15.0f, 0.22f * bodyH, 0.0f);
    glm::vec3 jRKnee = jRHip + glm::vec3( 15.0f, 0.22f * bodyH, 0.0f);
    glm::vec3 jLFoot = jLHip + glm::vec3(-25.0f, 0.45f * bodyH, 10.0f);
    glm::vec3 jRFoot = jRHip + glm::vec3( 25.0f, 0.45f * bodyH, 10.0f);

    if (isFullBody)
    {
        auto legSlice = [&](float fracMin, float fracMax, bool isRight) -> std::vector<Pt3>
        {
            const float y0 = topY + fracMin * bodyH;
            const float y1 = topY + fracMax * bodyH;
            std::vector<Pt3> out;
            for (const Pt3& p : personPts)
            {
                if (p.y >= y0 && p.y <= y1)
                {
                    if ((!isRight && p.x < pelvisCenter.x) || (isRight && p.x >= pelvisCenter.x))
                    {
                        out.push_back(p);
                    }
                }
            }
            return out;
        };

        jLKnee = ComputeCentroid(legSlice(0.68f, 0.80f, false), jLKnee);
        jRKnee = ComputeCentroid(legSlice(0.68f, 0.80f, true),  jRKnee);
        jLFoot = ComputeCentroid(legSlice(0.88f, 1.00f, false), jLFoot);
        jRFoot = ComputeCentroid(legSlice(0.88f, 1.00f, true),  jRFoot);
    }

    std::vector<glm::vec3> rawJoints(NUM_JOINTS);
    rawJoints[HEAD]           = jHead;
    rawJoints[NECK]           = jNeck;
    rawJoints[LEFT_SHOULDER]  = jLShoulder;
    rawJoints[RIGHT_SHOULDER] = jRShoulder;
    rawJoints[LEFT_ELBOW]     = jLElbow;
    rawJoints[RIGHT_ELBOW]    = jRElbow;
    rawJoints[LEFT_HAND]      = jLHand;
    rawJoints[RIGHT_HAND]     = jRHand;
    rawJoints[TORSO]          = jTorso;
    rawJoints[LEFT_HIP]       = jLHip;
    rawJoints[RIGHT_HIP]      = jRHip;
    rawJoints[LEFT_KNEE]      = jLKnee;
    rawJoints[RIGHT_KNEE]     = jRKnee;
    rawJoints[LEFT_FOOT]      = jLFoot;
    rawJoints[RIGHT_FOOT]     = jRFoot;

    // 5. Temporal smoothing for jitter-free real-time skeleton tracking
    if (!hasSmoothedJoints || smoothedJointsMm.size() != NUM_JOINTS)
    {
        smoothedJointsMm = rawJoints;
        hasSmoothedJoints = true;
    }
    else
    {
        const float a = std::clamp(smoothingAlpha, 0.05f, 1.0f);
        for (size_t i = 0; i < NUM_JOINTS; ++i)
        {
            smoothedJointsMm[i] = glm::mix(smoothedJointsMm[i], rawJoints[i], a);
        }
    }

    outResult.detected = true;
    outResult.jointsCamMm = smoothedJointsMm;
    outResult.centroidMm = jTorso;
    outResult.personHeightMm = H;
    return true;
}
