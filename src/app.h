/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

#pragma once

#include <deque>
#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <string>

#include "maincontext.h"
#include "XtionTransformConfig.h"

class CamerasConfig;
class CameraPathRenderer;
class DebugRenderer;
class FlyCam;
struct FrameBuffer;
class GaussianCloud;
class InputBuddy;
class MagicCarpet;
class PointCloud;
class PointRenderer;
class Program;
class SplatRenderer;
class TextRenderer;
struct Texture;
class VrConfig;
class XrBuddy;
class XtionCamera;
class DepthOverlayRenderer;
class DepthPoseDetector;
class PoseRenderer;
class AudioAnalyzer;
class CameraTour;

union SDL_Event;

class App
{
public:
    App(MainContext& mainContextIn);

    enum ParseResult
    {
        SUCCESS_RESULT,
        ERROR_RESULT,
        QUIT_RESULT
    };

    ParseResult ParseArguments(int argc, const char* argv[]);
    bool Init();
    bool IsFullscreen() const { return opt.fullscreen; }
    void UpdateFps(float fps);
    void ProcessEvent(const SDL_Event& event);
    bool Process(float dt);
    bool Render(float dt, const glm::ivec2& windowSize);

    using VoidCallback = std::function<void()>;
    void OnQuit(const VoidCallback& cb);

    using ResizeCallback = std::function<void(int, int)>;
    void OnResize(const ResizeCallback& cb);

    struct Options
    {
        enum class FrameBuffer
        {
            Default,
            HalfFloat,
            Float
        };
        bool vrMode = false;
        bool fullscreen = false;
        FrameBuffer frameBuffer = FrameBuffer::Default;
        bool drawCarpet = false;
        bool drawPointCloud = false;
        bool drawDebug = true;
        bool debugLogging = false;
        bool drawFps = true;
        bool drawXtionHud = false;
        bool drawXtionFrustum = false;
        bool depthPoseDetection = false;
        bool drawCameraFrustums = false;
        bool drawCameraPath = false;
        bool importFullSH = true;
        uint32_t maxSplats = 0; // 0 = no limit (use all splats from .ply)
        std::string audioDevice;
        int audioChannel = 0; // 0 = In1(L), 1 = In2(R), 2 = Mix(L+R)
        float audioNoiseGate = 0.0003f; // Raw RMS noise threshold for 5s window & rhythm detection
        float audioHighPassHz = 45.0f;  // Input high-pass cutoff (Hz) to strip DC/rumble (0 = off)
    };

protected:
    MainContext& mainContext;
    Options opt;
    std::string plyFilename;
    std::shared_ptr<DebugRenderer> debugRenderer;
    std::shared_ptr<CameraPathRenderer> cameraPathRenderer;
    std::shared_ptr<TextRenderer> textRenderer;
    std::shared_ptr<XrBuddy> xrBuddy;

    std::shared_ptr<CamerasConfig> camerasConfig;
    std::shared_ptr<VrConfig> vrConfig;

    int cameraIndex;
    std::shared_ptr<FlyCam> flyCam;
    std::shared_ptr<MagicCarpet> magicCarpet;

    std::shared_ptr<PointCloud> pointCloud;
    std::shared_ptr<GaussianCloud> gaussianCloud;
    std::shared_ptr<PointRenderer> pointRenderer;
    std::shared_ptr<SplatRenderer> splatRenderer;
    std::shared_ptr<XtionCamera> xtionCamera;
    std::shared_ptr<DepthOverlayRenderer> depthOverlayRenderer;
    std::shared_ptr<DepthPoseDetector> depthPoseDetector;
    std::shared_ptr<PoseRenderer> poseRenderer;
    std::shared_ptr<AudioAnalyzer> audioAnalyzer;
    std::shared_ptr<CameraTour> cameraTour;
    XtionTransformConfig xtionTransformConfig;
    std::string xtionCalibFilename;
    std::string cameraTourFilename;
    bool xtionCalibSaved = false;
    uint64_t lastPoseDepthFrameId = 0;
    bool depthPoseDetected = false;

    void DrawXtionFrustumGizmo();
    void DrawCameraTourGizmo();
    void UpdateDepthPoseDetection();

    int audioModMode = 0; // 0=Off, 1=3-View Beat Blend, 2=3-View+Complement, 3=GlobalPulse, 4=PerGaussian
    float audioIntensity = 1.8f;
    bool audioInitAttempted = false;

    // 5-second rolling audio history for adaptive transient detection & 3-view beat blend
    struct AudioHistorySample
    {
        float timeSec = 0.0f;
        float transient = 0.0f;
        float low = 0.0f;
        float mid = 0.0f;
        float high = 0.0f;
    };

    std::deque<AudioHistorySample> audioWindow5s;
    std::deque<float> recentHitTimes5s;
    float audioClockSec = 0.0f;
    float lastHitTimeSec = -10.0f;
    float estimatedBeatPeriodSec = 0.5f; // adapts from 5s inter-onset intervals

    // Simultaneous 3-view blend state (Normal + Global Bloom + Per-Gaussian)
    int phraseHitCount = 0;         // escalates Global & Per-Gaussian intensity per transient hit
    float phraseIntensityLevel = 0.0f;
    float beatGlobalEnv = 0.0f;     // fast beat-locked Global Bloom envelope
    float beatPerGaussEnv = 0.0f;   // fast beat-locked Per-Gaussian envelope
    float beatIntensityBoost = 0.0f;
    float morphGlobalWeight = 0.0f;
    float morphPerGaussWeight = 0.0f;
    float effectiveAudioIntensity = 1.8f;
    float prevAudioTransient = 0.0f;

    void SyncXtionTransform();
    void UpdateXtionHudText();
    void EnsureAudioInitialized();
    void UpdateAudioModulation(float dt = 0.0f);

    std::shared_ptr<Program> desktopProgram;
    std::shared_ptr<FrameBuffer> fbo;
    glm::ivec2 fboSize = {0, 0};
    std::shared_ptr<Texture> fboColorTex;

    std::shared_ptr<InputBuddy> inputBuddy;

    glm::vec2 virtualLeftStick;
    glm::vec2 virtualRightStick;
    glm::vec2 mouseLookStick;
    glm::ivec2 lastMousePos = {0, 0};
    bool mouseLook;
    float virtualRoll;
    float virtualUp;
    uint32_t fpsText;
    float lastFps = 0.0f;
    uint32_t xtionHudText = 0;
    uint32_t frameNum;

    VoidCallback quitCallback;
    ResizeCallback resizeCallback;

    std::vector<float> fpsVec;
};
