#include "CameraTour.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>

#include "core/log.h"
#include "core/util.h"

namespace
{
// Centripetal-like Catmull-Rom cubic interpolation (tension = 0.5)
glm::vec3 CatmullRom(const glm::vec3& p0, const glm::vec3& p1,
                     const glm::vec3& p2, const glm::vec3& p3, float t)
{
    const float t2 = t * t;
    const float t3 = t2 * t;
    return 0.5f * ((2.0f * p1) +
                   (-p0 + p2) * t +
                   (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
                   (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3);
}
} // namespace

CameraTour::CameraTour() = default;

void CameraTour::AddViewpoint(const glm::mat4& cameraMat)
{
    Viewpoint vp;
    glm::vec3 unusedScale;
    Decompose(cameraMat, &unusedScale, &vp.rot, &vp.pos);
    vp.rot = glm::normalize(vp.rot);
    viewpoints.push_back(vp);
}

bool CameraTour::RemoveLastViewpoint()
{
    if (viewpoints.empty())
    {
        return false;
    }
    viewpoints.pop_back();
    if (viewpoints.size() < 2)
    {
        Stop();
    }
    else if (currentSegment >= static_cast<int>(viewpoints.size()))
    {
        currentSegment = 0;
        segmentT = 0.0f;
    }
    return true;
}

void CameraTour::Clear()
{
    Stop();
    viewpoints.clear();
    currentSegment = 0;
    segmentT = 0.0f;
}

bool CameraTour::Start()
{
    if (viewpoints.size() < 2)
    {
        return false;
    }
    playing = true;
    rhythmWindow5s.clear();
    beatTimes5s.clear();
    clockSec = 0.0f;
    lastBeatSec = -10.0f;
    prevEnergy = 0.0f;
    beatSurgeEnv = 0.0f;
    smoothVelMul = 1.0f;
    ResetLookAround();
    if (currentSegment >= static_cast<int>(viewpoints.size()))
    {
        currentSegment = 0;
        segmentT = 0.0f;
    }
    return true;
}

void CameraTour::Stop()
{
    playing = false;
    ResetLookAround();
}

void CameraTour::ResetLookAround()
{
    lookYawRad = 0.0f;
    lookPitchRad = 0.0f;
    lookRollRad = 0.0f;
    lookIdleSec = 0.0f;
}

bool CameraTour::HasLookOffset() const
{
    return (std::fabs(lookYawRad) > 0.0004f) ||
           (std::fabs(lookPitchRad) > 0.0004f) ||
           (std::fabs(lookRollRad) > 0.0004f);
}

glm::quat CameraTour::GetLookOffsetQuat() const
{
    const glm::quat qYaw = glm::angleAxis(lookYawRad, glm::vec3(0.0f, 1.0f, 0.0f));
    const glm::quat qPitch = glm::angleAxis(lookPitchRad, glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::quat qRoll = glm::angleAxis(lookRollRad, glm::vec3(0.0f, 0.0f, -1.0f));
    return glm::normalize(qYaw * qPitch * qRoll);
}

void CameraTour::UpdateLookAround(float dt, float yawDeltaRad, float pitchDeltaRad, float rollDeltaRad, bool inputActive)
{
    const float safeDt = std::clamp(dt, 0.0f, 0.1f);
    constexpr float PI = 3.14159265359f;
    constexpr float TWO_PI = 6.28318530718f;

    if (inputActive)
    {
        lookIdleSec = 0.0f;
        lookYawRad += yawDeltaRad;
        // Wrap yaw to [-pi, +pi] so returning always takes the shortest angular path
        lookYawRad = std::fmod(lookYawRad + PI, TWO_PI);
        if (lookYawRad < 0.0f)
        {
            lookYawRad += TWO_PI;
        }
        lookYawRad -= PI;

        lookPitchRad = std::clamp(lookPitchRad + pitchDeltaRad, -1.35f, 1.35f);
        lookRollRad = std::clamp(lookRollRad + rollDeltaRad, -1.0f, 1.0f);
    }
    else if (HasLookOffset())
    {
        lookIdleSec += safeDt;
        // Brief gentle hold (0.35s) after input stops, then ramp smoothly into a slow glide back
        constexpr float HOLD_SEC = 0.35f;
        constexpr float RAMP_SEC = 0.85f;
        constexpr float RETURN_TAU_SEC = 1.35f;
        const float returnRamp = std::clamp((lookIdleSec - HOLD_SEC) / RAMP_SEC, 0.0f, 1.0f);
        if (returnRamp > 0.0f && safeDt > 0.0f)
        {
            const float decay = std::exp(-(safeDt * returnRamp) / RETURN_TAU_SEC);
            lookYawRad *= decay;
            lookPitchRad *= decay;
            lookRollRad *= decay;
            if (!HasLookOffset())
            {
                ResetLookAround();
            }
        }
    }
}

bool CameraTour::TogglePlay()
{
    if (playing)
    {
        Stop();
        return false;
    }
    return Start();
}

void CameraTour::UpdateRhythm(float dt, const AudioMetrics& audio, bool audioActive)
{
    const float safeDt = std::clamp(dt, 0.0f, 0.1f);
    clockSec += safeDt;

    if (!audioActive || !audio.isCapturing)
    {
        // Graceful gentle breathing motion when no audio source is active
        const float breathe = 0.85f + 0.30f * std::sin(clockSec * 1.3f);
        smoothVelMul += (breathe - smoothVelMul) * (1.0f - std::exp(-safeDt / 0.15f));
        currentVelocityMul = smoothVelMul;
        return;
    }

    // Combined rhythmic energy favoring kicks/bass + transients
    const float energy = 0.60f * audio.transient + 0.45f * audio.low + 0.15f * audio.mid;

    constexpr float WINDOW_SEC = 5.0f;
    rhythmWindow5s.push_back({clockSec, energy});
    while (!rhythmWindow5s.empty() && (clockSec - rhythmWindow5s.front().timeSec) > WINDOW_SEC)
    {
        rhythmWindow5s.pop_front();
    }
    while (!beatTimes5s.empty() && (clockSec - beatTimes5s.front()) > WINDOW_SEC)
    {
        beatTimes5s.pop_front();
    }

    // Compute rolling 5s mean & standard deviation for adaptive beat onset detection
    float mean = 0.0f;
    float stdDev = 0.0f;
    if (!rhythmWindow5s.empty())
    {
        double sum = 0.0;
        for (const auto& s : rhythmWindow5s) sum += s.energy;
        mean = static_cast<float>(sum / static_cast<double>(rhythmWindow5s.size()));
        double varSum = 0.0;
        for (const auto& s : rhythmWindow5s)
        {
            double d = static_cast<double>(s.energy) - mean;
            varSum += d * d;
        }
        stdDev = static_cast<float>(std::sqrt(varSum / static_cast<double>(rhythmWindow5s.size())));
    }

    const float sinceBeat = clockSec - lastBeatSec;
    const float minRefractory = std::clamp(estimatedBeatPeriodSec * 0.48f, 0.20f, 0.38f);
    const float beatThresh = std::max(0.20f, mean + 0.90f * stdDev);
    const float slope = energy - prevEnergy;
    prevEnergy = energy;

    if (audio.aboveGate && sinceBeat >= minRefractory && slope > 0.03f && energy >= beatThresh)
    {
        lastBeatSec = clockSec;
        beatTimes5s.push_back(clockSec);

        // Estimate tempo from median inter-beat interval in the 5-second window
        if (beatTimes5s.size() >= 3)
        {
            std::vector<float> iois;
            iois.reserve(beatTimes5s.size() - 1);
            for (size_t i = 1; i < beatTimes5s.size(); ++i)
            {
                const float ioi = beatTimes5s[i] - beatTimes5s[i - 1];
                if (ioi >= 0.25f && ioi <= 1.25f)
                {
                    iois.push_back(ioi);
                }
            }
            if (!iois.empty())
            {
                std::sort(iois.begin(), iois.end());
                const float medianIoi = iois[iois.size() / 2];
                estimatedBeatPeriodSec += (medianIoi - estimatedBeatPeriodSec) * 0.25f;
            }
        }

        // Fire a punchy velocity surge proportional to hit strength above baseline
        const float hitNorm = std::clamp((energy - mean) / std::max(0.18f, stdDev * 2.2f), 0.35f, 1.4f);
        beatSurgeEnv = std::max(beatSurgeEnv, hitNorm);
    }

    // Tempo-coupled decay: fast surge on the kick, smooth slow-mo float between kicks
    const float decayTau = std::clamp(estimatedBeatPeriodSec * 0.42f, 0.12f, 0.38f);
    if (safeDt > 0.0f)
    {
        beatSurgeEnv *= std::exp(-safeDt / decayTau);
    }

    const float estBpm = 60.0f / std::max(estimatedBeatPeriodSec, 0.25f);
    const float tempoFactor = std::clamp(estBpm / 110.0f, 0.55f, 1.80f);

    // Subtle sinusoidal beat-phase groove + strong beat surge, calming down during quiet passages
    float targetVelMul;
    if (sinceBeat > 2.2f && audio.rms < 0.06f)
    {
        // Calm slow drift during ambient silence / breakdown
        targetVelMul = 0.32f;
    }
    else
    {
        const float phase = std::fmod(sinceBeat / std::max(estimatedBeatPeriodSec, 0.25f), 1.0f);
        const float groove = 0.28f + 0.18f * (0.5f + 0.5f * std::cos(phase * 6.2831853f));
        targetVelMul = tempoFactor * (groove + 2.15f * beatSurgeEnv);
    }

    targetVelMul = std::clamp(targetVelMul, 0.18f, 4.2f);
    const float smoothTau = (targetVelMul > smoothVelMul) ? 0.030f : 0.10f;
    const float alpha = (safeDt > 0.0f) ? (1.0f - std::exp(-safeDt / smoothTau)) : 1.0f;
    smoothVelMul += (targetVelMul - smoothVelMul) * alpha;
    currentVelocityMul = smoothVelMul;
}

glm::mat4 CameraTour::EvaluatePose(int segIdx, float t) const
{
    const int n = static_cast<int>(viewpoints.size());
    if (n == 0)
    {
        return glm::mat4(1.0f);
    }
    if (n == 1)
    {
        return MakeMat4(viewpoints[0].rot, viewpoints[0].pos);
    }

    auto wrap = [n](int idx) -> int
    {
        int r = idx % n;
        return r < 0 ? r + n : r;
    };

    const int i0 = wrap(segIdx - 1);
    const int i1 = wrap(segIdx);
    const int i2 = wrap(segIdx + 1);
    const int i3 = wrap(segIdx + 2);

    const float u = std::clamp(t, 0.0f, 1.0f);

    glm::vec3 pos;
    if (n == 2)
    {
        // Smooth cosine ease between 2 viewpoints
        const float s = u * u * (3.0f - 2.0f * u);
        pos = glm::mix(viewpoints[i1].pos, viewpoints[i2].pos, s);
    }
    else
    {
        pos = CatmullRom(viewpoints[i0].pos, viewpoints[i1].pos, viewpoints[i2].pos, viewpoints[i3].pos, u);
    }

    // Shortest-arc slerp with gentle cubic smoothing at segment endpoints for 2-point loops
    glm::quat q1 = viewpoints[i1].rot;
    glm::quat q2 = viewpoints[i2].rot;
    if (glm::dot(q1, q2) < 0.0f)
    {
        q2 = -q2;
    }
    const float rotU = (n == 2) ? (u * u * (3.0f - 2.0f * u)) : u;
    const glm::quat rot = glm::normalize(glm::slerp(q1, q2, rotU));

    return MakeMat4(rot, pos);
}

bool CameraTour::Update(float dt, const AudioMetrics& audio, bool audioActive, glm::mat4& outCameraMat)
{
    if (!playing || viewpoints.size() < 2)
    {
        return false;
    }

    const float safeDt = std::clamp(dt, 0.0f, 0.1f);
    UpdateRhythm(safeDt, audio, audioActive);

    const int n = static_cast<int>(viewpoints.size());
    const int i1 = currentSegment % n;
    const int i2 = (currentSegment + 1) % n;

    // Normalize travel speed by segment spatial + rotational span so short & long hops feel balanced
    const float distM = glm::length(viewpoints[i2].pos - viewpoints[i1].pos);
    const float dotQ = std::clamp(std::fabs(glm::dot(viewpoints[i1].rot, viewpoints[i2].rot)), 0.0f, 1.0f);
    const float angleRad = 2.0f * std::acos(dotQ);
    const float effectiveSpan = std::max(0.60f, distM + angleRad * 0.85f);

    // Advance parametric t along segment proportional to baseSpeed * rhythm velocity multiplier
    const float dtSeg = (safeDt * baseSpeed * 2.2f * currentVelocityMul) / effectiveSpan;
    segmentT += dtSeg;
    while (segmentT >= 1.0f)
    {
        segmentT -= 1.0f;
        currentSegment = (currentSegment + 1) % n;
    }

    glm::mat4 basePose = EvaluatePose(currentSegment, segmentT);
    if (HasLookOffset())
    {
        const glm::vec3 basePos = glm::vec3(basePose[3]);
        const glm::quat baseRot = glm::normalize(glm::quat(glm::mat3(basePose)));
        const glm::quat finalRot = glm::normalize(baseRot * GetLookOffsetQuat());
        outCameraMat = MakeMat4(finalRot, basePos);
    }
    else
    {
        outCameraMat = basePose;
    }
    return true;
}

bool CameraTour::SaveJson(const std::string& filename) const
{
    try
    {
        nlohmann::json j;
        j["baseSpeed"] = baseSpeed;
        nlohmann::json arr = nlohmann::json::array();
        for (const Viewpoint& vp : viewpoints)
        {
            arr.push_back({
                {"pos", {vp.pos.x, vp.pos.y, vp.pos.z}},
                {"rot", {vp.rot.w, vp.rot.x, vp.rot.y, vp.rot.z}}
            });
        }
        j["viewpoints"] = arr;

        std::ofstream ofs(filename);
        if (!ofs.is_open())
        {
            Log::E("CameraTour: failed to open \"%s\" for writing\n", filename.c_str());
            return false;
        }
        ofs << std::setw(2) << j << "\n";
        return ofs.good();
    }
    catch (const std::exception& e)
    {
        Log::E("CameraTour::SaveJson failed: %s\n", e.what());
        return false;
    }
}

bool CameraTour::LoadJson(const std::string& filename)
{
    try
    {
        std::ifstream ifs(filename);
        if (!ifs.is_open())
        {
            return false;
        }
        nlohmann::json j = nlohmann::json::parse(ifs);
        if (!j.contains("viewpoints") || !j["viewpoints"].is_array())
        {
            return false;
        }

        std::vector<Viewpoint> loaded;
        for (const auto& item : j["viewpoints"])
        {
            if (item.contains("pos") && item["pos"].size() == 3 &&
                item.contains("rot") && item["rot"].size() == 4)
            {
                Viewpoint vp;
                vp.pos = glm::vec3(item["pos"][0].get<float>(),
                                   item["pos"][1].get<float>(),
                                   item["pos"][2].get<float>());
                vp.rot = glm::normalize(glm::quat(item["rot"][0].get<float>(),
                                                  item["rot"][1].get<float>(),
                                                  item["rot"][2].get<float>(),
                                                  item["rot"][3].get<float>()));
                loaded.push_back(vp);
            }
        }
        if (loaded.empty())
        {
            return false;
        }

        Stop();
        viewpoints = std::move(loaded);
        currentSegment = 0;
        segmentT = 0.0f;
        if (j.contains("baseSpeed") && j["baseSpeed"].is_number())
        {
            baseSpeed = std::clamp(j["baseSpeed"].get<float>(), 0.05f, 4.0f);
        }
        return true;
    }
    catch (const std::exception& e)
    {
        Log::W("CameraTour::LoadJson(\"%s\") failed: %s\n", filename.c_str(), e.what());
        return false;
    }
}
