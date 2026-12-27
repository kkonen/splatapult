#pragma once

#include <deque>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <string>
#include <vector>

#include "AudioAnalyzer.h"

// Records camera viewpoints and smoothly flies between them along a closed
// Catmull-Rom / Slerp spline with velocity dynamically modulated by detected
// audio rhythm (beat hits + estimated BPM).
class CameraTour
{
public:
    struct Viewpoint
    {
        glm::vec3 pos = glm::vec3(0.0f);
        glm::quat rot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    };

    CameraTour();

    void AddViewpoint(const glm::mat4& cameraMat);
    bool RemoveLastViewpoint();
    void Clear();

    size_t GetViewpointCount() const { return viewpoints.size(); }
    const std::vector<Viewpoint>& GetViewpoints() const { return viewpoints; }

    bool Start();
    void Stop();
    bool TogglePlay();
    bool IsPlaying() const { return playing; }

    void SetBaseSpeed(float speed) { baseSpeed = speed; }
    float GetBaseSpeed() const { return baseSpeed; }
    float GetCurrentVelocityMultiplier() const { return currentVelocityMul; }
    float GetEstimatedBpm() const { return (estimatedBeatPeriodSec > 0.1f) ? (60.0f / estimatedBeatPeriodSec) : 0.0f; }
    int GetCurrentSegment() const { return currentSegment; }

    // Advances tour along spline using rhythm-driven velocity and writes the interpolated
    // camera-to-world matrix into outCameraMat (including any temporary look-around offset).
    // Returns true if outCameraMat was updated.
    bool Update(float dt, const AudioMetrics& audio, bool audioActive, glm::mat4& outCameraMat);

    // Applies temporary user look-around (mouse drag / arrow keys / gamepad right stick / roll)
    // while in tour mode. When no look input is active, smoothly drifts back to the tour view.
    void UpdateLookAround(float dt, float yawDeltaRad, float pitchDeltaRad, float rollDeltaRad, bool inputActive);
    void ResetLookAround();
    bool HasLookOffset() const;
    glm::quat GetLookOffsetQuat() const;

    // Evaluates the closed Catmull-Rom + Slerp camera pose at segment index + local t in [0,1].
    glm::mat4 EvaluatePose(int segIdx, float t) const;

    bool SaveJson(const std::string& filename) const;
    bool LoadJson(const std::string& filename);

private:
    void UpdateRhythm(float dt, const AudioMetrics& audio, bool audioActive);

    std::vector<Viewpoint> viewpoints;
    bool playing = false;

    int currentSegment = 0;
    float segmentT = 0.0f;

    float baseSpeed = 0.45f;          // base normalized segments/sec (adjusted by segment distance)
    float currentVelocityMul = 1.0f;  // live rhythm-modulated velocity multiplier

    // Lightweight 5-second rolling rhythm detector
    struct RhythmSample
    {
        float timeSec = 0.0f;
        float energy = 0.0f;
    };
    std::deque<RhythmSample> rhythmWindow5s;
    std::deque<float> beatTimes5s;
    float clockSec = 0.0f;
    float lastBeatSec = -10.0f;
    float prevEnergy = 0.0f;
    float estimatedBeatPeriodSec = 0.50f; // default 120 BPM
    float beatSurgeEnv = 0.0f;            // punchy velocity boost on each detected beat
    float smoothVelMul = 1.0f;

    // Temporary look-around offset during tour playback (auto-returns smoothly to 0 when idle)
    float lookYawRad = 0.0f;
    float lookPitchRad = 0.0f;
    float lookRollRad = 0.0f;
    float lookIdleSec = 0.0f;
};
