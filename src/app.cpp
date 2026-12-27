/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

#include "app.h"

#ifndef __ANDROID__
#define USE_SDL
#include <GL/glew.h>
#endif

#ifdef USE_SDL
#include <SDL2/SDL.h>
#endif

#include <cstdio>
#include <filesystem>
#include <thread>

#ifdef TRACY_ENABLE
#include <tracy/Tracy.hpp>
#else
#define ZoneScoped
#define ZoneScopedNC(NAME, COLOR)
#endif

#include "core/framebuffer.h"
#include "core/log.h"
#include "core/debugrenderer.h"
#include "core/inputbuddy.h"
#include "core/optionparser.h"
#include "core/textrenderer.h"
#include "core/texture.h"
#include "core/util.h"
#include "core/xrbuddy.h"

#include "camerasconfig.h"
#include "camerapathrenderer.h"
#include "flycam.h"
#include "gaussiancloud.h"
#include "magiccarpet.h"
#include "pointcloud.h"
#include "pointrenderer.h"
#include "splatrenderer.h"
#include "vrconfig.h"
#include "XtionCamera.h"
#include "DepthOverlayRenderer.h"
#include "DepthPoseDetector.h"
#include "PoseRenderer.h"
#include "AudioAnalyzer.h"
#include "CameraTour.h"

enum optionIndex
{
    UNKNOWN,
    OPENXR,
    FULLSCREEN,
    DEBUG,
    HELP,
    FP16,
    FP32,
    NOSH,
    AUDIO_DEV,
    AUDIO_CH,
    NOISE_GATE,
    HIGH_PASS,
    MAX_SPLATS,
    NO_FPS,
};

struct Arg : public option::Arg
{
    static option::ArgStatus Required(const option::Option& option, bool msg)
    {
        if (option.arg != nullptr && option.arg[0] != '\0')
        {
            return option::ARG_OK;
        }
        if (msg)
        {
            std::cerr << "Option '" << option.name << "' requires an argument\n";
        }
        return option::ARG_ILLEGAL;
    }
};

const option::Descriptor usage[] =
{
    { UNKNOWN, 0, "", "", option::Arg::None, "USAGE: splatapult [options] FILE.ply\n\nOptions:" },
    { HELP, 0, "h", "help", option::Arg::None,            "  -h, --help        Print usage and exit." },
    { OPENXR, 0, "v", "openxr", option::Arg::None,        "  -v, --openxr      Launch app in vr mode, using openxr runtime." },
    { FULLSCREEN, 0, "f", "fullscren", option::Arg::None, "  -f, --fullscreen  Launch window in fullscreen." },
    { DEBUG, 0, "d", "debug", option::Arg::None,          "  -d, --debug       Enable verbose debug logging." },
    { FP16, 0, "", "fp16", option::Arg::None,             "  --fp16            Use 16-bit half-precision floating frame buffer, to reduce color banding artifacts" },
    { FP32, 0, "", "fp32", option::Arg::None,             "  --fp32            Use 32-bit floating point frame buffer, to reduce color banding even more" },
    { NOSH, 0, "", "nosh", option::Arg::None,             "  --nosh            Don't load/render full sh, this will reduce memory usage and higher performance" },
    { AUDIO_DEV, 0, "", "audio-device", Arg::Required,    "  --audio-device=NAME  Prefer PulseAudio capture source matching NAME (e.g. DUO-CAPTURE)" },
    { AUDIO_CH, 0, "", "audio-channel", Arg::Required,    "  --audio-channel=CH   Audio input channel: 1 (Input 1/Left, default), 2 (Input 2/Right), or mix" },
    { NOISE_GATE, 0, "", "noise-gate", Arg::Required,     "  --noise-gate=VAL     Raw RMS mic noise threshold for 5s transient window (default 0.0003, 0=off)" },
    { HIGH_PASS, 0, "", "high-pass", Arg::Required,       "  --high-pass=HZ       Input high-pass filter cutoff in Hz to remove rumble (default 45, 0=off)" },
    { MAX_SPLATS, 0, "", "max-splats", Arg::Required,     "  --max-splats=N       Prune loaded cloud to N highest-priority splats (great for iGPUs/NUCs)" },
    { NO_FPS, 0, "", "no-fps", option::Arg::None,         "  --no-fps             Start with the FPS counter hidden (toggle anytime with F1)" },
    { UNKNOWN, 0, "", "", option::Arg::None,              "\nExamples:\n  splatapult data/test.ply\n  splatapult --audio-device=DUO-CAPTURE --audio-channel=1 data/test.ply" },
    { 0, 0, 0, 0, 0, 0}
};

const float Z_NEAR = 0.1f;
const float Z_FAR = 1000.0f;
const float FOVY = glm::radians(45.0f);

const float MOVE_SPEED = 2.5f;
const float ROT_SPEED = 1.15f;

const glm::vec4 WHITE = glm::vec4(1.0f, 1.0f, 1.0f, 1.0f);
const glm::vec4 BLACK = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
const int TEXT_NUM_ROWS = 25;

#include <string>
#include <filesystem>
#include <iostream>

// searches for file named configFilename, dir that contains plyFilename, it's parent and grandparent dirs.
static std::string FindConfigFile(const std::string& plyFilename, const std::string& configFilename)
{
    std::filesystem::path plyPath(plyFilename);

    if (!std::filesystem::exists(plyPath) || !std::filesystem::is_regular_file(plyPath))
    {
        Log::E("PLY file does not exist or is not a file: \"%s\"", plyFilename.c_str());
        return "";
    }

    std::filesystem::path directory = plyPath.parent_path();

    for (int i = 0; i < 3; ++i) // Check current, parent, and grandparent directories
    {
        std::filesystem::path configPath = directory / configFilename;
        if (std::filesystem::exists(configPath) && std::filesystem::is_regular_file(configPath))
        {
            return configPath.string();
        }
        if (directory.has_parent_path())
        {
            directory = directory.parent_path();
        }
        else
        {
            break;
        }
    }

    return "";
}

static std::string GetFilenameWithoutExtension(const std::string& filepath)
{
    std::filesystem::path pathObj(filepath);

    // Check if the path has a stem (the part of the path before the extension)
    if (pathObj.has_stem())
    {
        return pathObj.stem().string();
    }

    // If there is no stem, return an empty string
    return "";
}

static std::string MakeVrConfigFilename(const std::string& plyFilename)
{
    std::filesystem::path plyPath(plyFilename);
    std::filesystem::path directory = plyPath.parent_path();
    std::string plyNoExt = GetFilenameWithoutExtension(plyFilename) + "_vr.json";
    std::filesystem::path configPath = directory / plyNoExt;
    return configPath.string();
}

static std::string MakeXtionCalibFilename(const std::string& plyFilename)
{
    std::filesystem::path plyPath(plyFilename);
    std::filesystem::path directory = plyPath.parent_path();
    std::string plyNoExt = GetFilenameWithoutExtension(plyFilename) + "_xtion_calib.json";
    std::filesystem::path configPath = directory / plyNoExt;
    return configPath.string();
}

static std::string MakeCameraTourFilename(const std::string& plyFilename)
{
    std::filesystem::path plyPath(plyFilename);
    std::filesystem::path directory = plyPath.parent_path();
    std::string plyNoExt = GetFilenameWithoutExtension(plyFilename) + "_tour.json";
    std::filesystem::path configPath = directory / plyNoExt;
    return configPath.string();
}

static void Clear(glm::ivec2 windowSize, bool setViewport = true)
{
    int width = windowSize.x;
    int height = windowSize.y;
    if (setViewport)
    {
        glViewport(0, 0, width, height);
    }

    // pre-multiplied alpha blending
    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

    glm::vec4 clearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClearColor(clearColor.r, clearColor.g, clearColor.b, clearColor.a);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // NOTE: if depth buffer has less then 24 bits, it can mess up splat rendering.
    glEnable(GL_DEPTH_TEST);
}

// Draw a textured quad over the entire screen.
static void RenderDesktop(glm::ivec2 windowSize, std::shared_ptr<Program> desktopProgram, uint32_t colorTexture, bool adjustAspect)
{
    int width = windowSize.x;
    int height = windowSize.y;

    glViewport(0, 0, width, height);
    glm::vec4 clearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClearColor(clearColor.x, clearColor.y, clearColor.z, clearColor.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glm::mat4 projMat = glm::ortho(0.0f, (float)width, 0.0f, (float)height, -10.0f, 10.0f);

    if (colorTexture > 0)
    {
        desktopProgram->Bind();
        desktopProgram->SetUniform("modelViewProjMat", projMat);
        desktopProgram->SetUniform("color", glm::vec4(1.0f));

        // use texture unit 0 for colorTexture
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, colorTexture);
        desktopProgram->SetUniform("colorTexture", 0);

        glm::vec2 xyLowerLeft(0.0f, 0.0f);
        glm::vec2 xyUpperRight((float)width, (float)height);
        if (adjustAspect)
        {
            xyLowerLeft = glm::vec2(0.0f, (height - width) / 2.0f);
            xyUpperRight = glm::vec2((float)width, (height + width) / 2.0f);
        }
        glm::vec2 uvLowerLeft(0.0f, 0.0f);
        glm::vec2 uvUpperRight(1.0f, 1.0f);

        float depth = -9.0f;
        glm::vec3 positions[] = {glm::vec3(xyLowerLeft, depth), glm::vec3(xyUpperRight.x, xyLowerLeft.y, depth),
                                 glm::vec3(xyUpperRight, depth), glm::vec3(xyLowerLeft.x, xyUpperRight.y, depth)};
        desktopProgram->SetAttrib("position", positions);

        glm::vec2 uvs[] = {uvLowerLeft, glm::vec2(uvUpperRight.x, uvLowerLeft.y),
                           uvUpperRight, glm::vec2(uvLowerLeft.x, uvUpperRight.y)};
        desktopProgram->SetAttrib("uv", uvs);

        const size_t NUM_INDICES = 6;
        uint16_t indices[NUM_INDICES] = {0, 1, 2, 0, 2, 3};
        glDrawElements(GL_TRIANGLES, NUM_INDICES, GL_UNSIGNED_SHORT, indices);
    }
}

static std::shared_ptr<PointCloud> LoadPointCloud(const std::string& plyFilename, bool useLinearColors)
{
    auto pointCloud = std::make_shared<PointCloud>(useLinearColors);

    if (!pointCloud->ImportPly(plyFilename))
    {
        Log::E("Error loading PointCloud!\n");
        return nullptr;
    }
    return pointCloud;
}

static std::shared_ptr<GaussianCloud> LoadGaussianCloud(const std::string& plyFilename, const App::Options& opt)
{
    GaussianCloud::Options options = {0};
#ifdef __ANDROID__
    options.importFullSH = false;
    options.exportFullSH = false;
#else
    options.importFullSH = opt.importFullSH;
    options.exportFullSH = true;
#endif
    auto gaussianCloud = std::make_shared<GaussianCloud>(options);
    if (!gaussianCloud->ImportPly(plyFilename))
    {
        Log::E("Error loading GaussianCloud!\n");
        return nullptr;
    }

    return gaussianCloud;
}

static void PrintControls()
{
    fprintf(stdout, "\
\n\
Desktop Controls\n\
--------------------\n\
* wasd - move\n\
* arrow keys - look\n\
* right mouse button - hold down for mouse look.\n\
* gamepad - if present, right stick to rotate, left stick to move, bumpers to roll\n\
* c - toggle between initial SfM point cloud (if present) and gaussian splats.\n\
* n - jump to next camera\n\
* p - jump to previous camera\n\
* o - cycle Xtion depth overlay (Off / 3D Point Cloud / 2D HUD / Both)\n\
* F3 - toggle Xtion 3D depth point cloud visibility on/off (when camera/mockup active)\n\
* F4 - toggle 30 FPS mockup Xtion depth stream & synthetic depth image\n\
* F5 / F6 - save / reload Xtion-to-splat calibration (<scene>_xtion_calib.json)\n\
* F7 - toggle 2D depth HUD between corner PiP and translucent full-screen alignment overlay\n\
* F8 - toggle 3D Xtion camera frustum & origin axes calibration gizmo\n\
* F9 - toggle live depth-based 3D pose detection on/off (horizontal Xtion camera / mockup)\n\
* F10 - toggle depth image/cloud off (pose-only view while depth tracking keeps running)\n\
* v - toggle 3D pose skeleton visibility\n\
* z - toggle 3D pose skeleton depth test (occluded vs always visible)\n\
* F2 - toggle Xtion/Pose calibration HUD readout\n\
* F1 - toggle FPS counter on/off\n\
* j/l, u/m, i/k - calibrate Xtion translation X, Y, Z (hold Shift for fine step)\n\
* 1/2, 3/4, 5/6 - calibrate Xtion pitch, yaw, roll (hold Shift for fine step)\n\
* - / = - calibrate Xtion scale down / up (hold Shift for fine step)\n\
* b - align Xtion transform to current camera pose\n\
* 0 - reset Xtion transform to default\n\
* x - print current Xtion modelTransform to console\n\
* r - cycle audio-reactive splat mode (Off / 3-View Beat Blend / 3-View + Neon / Global Pulse / Per-Gaussian)\n\
* [ / ] - decrease / increase audio reactivity sensitivity (hold Shift for fine step)\n\
* \\ - cycle audio capture device (Roland DUO-CAPTURE / mic / Demo Beat / loopback)\n\
* ' - cycle audio input channel: In1(L) / In2(R) / Mix(L+R)\n\
* PageUp / PageDown - raise / lower microphone noise threshold for 5s window\n\
* 7 - record current camera viewpoint for rhythm-driven tour\n\
* 8 - undo last recorded viewpoint (Shift+8 to clear all)\n\
* 9 - play / pause rhythm-driven camera tour between recorded viewpoints\n\
* , / . - decrease / increase camera tour base speed\n\
* ; - save camera tour (<scene>_tour.json; Shift+; to reload)\n\
\n\
VR Controls\n\
---------------\n\
* c - toggle between initial SfM point cloud (if present) and gaussian splats.\n\
* left stick - move\n\
* right stick - snap turn\n\
* f - show hide floor carpet.\n\
* single grab - translate the world.\n\
* double grab - rotate and translate the world.\n\
* triple grab - (double grab while trigger is depressed) scale, rotate and translate the world.\n\
* return - save the current position and orientation/scale of the world into a vr.json file.\n\
\n");
}

App::App(MainContext& mainContextIn):
    mainContext(mainContextIn)
{
    cameraIndex = 0;
    virtualLeftStick = glm::vec2(0.0f, 0.0f);
    virtualRightStick = glm::vec2(0.0f, 0.0f);
    mouseLookStick = glm::vec2(0.0f, 0.0f);
    mouseLook = false;
    virtualRoll = 0.0f;
    virtualUp = 0.0f;
    frameNum = 0;
}

App::ParseResult App::ParseArguments(int argc, const char* argv[])
{
    // skip program name
    if (argc > 0)
    {
        argc--;
        argv++;
    }
    option::Stats stats(usage, argc, argv);
    std::vector<option::Option> options(stats.options_max);
    std::vector<option::Option> buffer(stats.buffer_max);
    option::Parser parse(usage, argc, argv, options.data(), buffer.data());

    if (parse.error())
    {
        return ERROR_RESULT;
    }

    if (options[HELP] || argc == 0)
    {
        option::printUsage(std::cout, usage);
        PrintControls();
        return QUIT_RESULT;
    }

    if (options[OPENXR])
    {
        opt.vrMode = true;
    }

    if (options[FULLSCREEN])
    {
        opt.fullscreen = true;
    }

    if (options[DEBUG])
    {
        opt.debugLogging = true;
    }

    if (options[FP32])
    {
        opt.frameBuffer = Options::FrameBuffer::Float;
    }
    else if (options[FP16])
    {
        opt.frameBuffer = Options::FrameBuffer::HalfFloat;
    }

    opt.importFullSH = options[NOSH] ? false : true;

    if (options[AUDIO_DEV] && options[AUDIO_DEV].arg)
    {
        opt.audioDevice = options[AUDIO_DEV].arg;
    }
    if (options[AUDIO_CH] && options[AUDIO_CH].arg)
    {
        std::string chArg = options[AUDIO_CH].arg;
        if (chArg == "1" || chArg == "l" || chArg == "L" || chArg == "left")
        {
            opt.audioChannel = 0;
        }
        else if (chArg == "2" || chArg == "r" || chArg == "R" || chArg == "right")
        {
            opt.audioChannel = 1;
        }
        else if (chArg == "mix" || chArg == "both" || chArg == "mono")
        {
            opt.audioChannel = 2;
        }
    }

    if (options[NOISE_GATE] && options[NOISE_GATE].arg)
    {
        try
        {
            float val = std::stof(options[NOISE_GATE].arg);
            opt.audioNoiseGate = std::clamp(val, 0.0f, 0.5f);
        }
        catch (...)
        {
            Log::W("Invalid --noise-gate value \"%s\"; ignoring\n", options[NOISE_GATE].arg);
        }
    }
    if (options[HIGH_PASS] && options[HIGH_PASS].arg)
    {
        try
        {
            float val = std::stof(options[HIGH_PASS].arg);
            opt.audioHighPassHz = std::clamp(val, 0.0f, 500.0f);
        }
        catch (...)
        {
            Log::W("Invalid --high-pass value \"%s\"; ignoring\n", options[HIGH_PASS].arg);
        }
    }
    if (options[MAX_SPLATS] && options[MAX_SPLATS].arg)
    {
        try
        {
            long val = std::stol(options[MAX_SPLATS].arg);
            if (val > 0)
            {
                opt.maxSplats = static_cast<uint32_t>(val);
            }
        }
        catch (...)
        {
            Log::W("Invalid --max-splats value \"%s\"; ignoring\n", options[MAX_SPLATS].arg);
        }
    }

    if (options[NO_FPS])
    {
        opt.drawFps = false;
    }

    bool unknownOptionFound = false;
    for (option::Option* opt = options[UNKNOWN]; opt; opt = opt->next())
    {
        unknownOptionFound = true;
        std::cout << "Unknown option: " << std::string(opt->name,opt->namelen) << "\n";
    }
    if (unknownOptionFound)
    {
        return ERROR_RESULT;
    }

    if (parse.nonOptionsCount() == 0)
    {
        std::cout << "Expected filename argument\n";
        return ERROR_RESULT;
    }
    else
    {
        plyFilename = parse.nonOption(0);
    }

    Log::SetLevel(opt.debugLogging ? Log::Debug : Log::Warning);

    std::filesystem::path plyPath(plyFilename);
    if (!std::filesystem::exists(plyPath) || !std::filesystem::is_regular_file(plyPath))
    {
        Log::E("Invalid file \"%s\"\n", plyFilename.c_str());
        return ERROR_RESULT;
    }

    return SUCCESS_RESULT;
}

bool App::Init()
{
    bool isFramebufferSRGBEnabled = opt.vrMode;

#ifndef __ANDROID__
    // AJT: ANDROID: TODO: make sure colors are accurate on android.
    if (isFramebufferSRGBEnabled)
    {
        // necessary for proper color conversion
        glEnable(GL_FRAMEBUFFER_SRGB);
    }
    else
    {
        glDisable(GL_FRAMEBUFFER_SRGB);
    }

    GLenum err = glewInit();
    if (GLEW_OK != err)
    {
        Log::E("Error: %s\n", glewGetErrorString(err));
        return false;
    }
#endif

    debugRenderer = std::make_shared<DebugRenderer>();
    if (!debugRenderer->Init())
    {
        Log::E("DebugRenderer Init failed\n");
        return false;
    }

    textRenderer = std::make_shared<TextRenderer>();
    if (!textRenderer->Init("font/JetBrainsMono-Medium.json", "font/JetBrainsMono-Medium.png"))
    {
        Log::E("TextRenderer Init failed\n");
        return false;
    }

    if (opt.vrMode)
    {
        xrBuddy = std::make_shared<XrBuddy>(mainContext, glm::vec2(Z_NEAR, Z_FAR));
        if (!xrBuddy->Init())
        {
            Log::E("OpenXR Init failed\n");
            return false;
        }
    }

    std::string camerasConfigFilename = FindConfigFile(plyFilename, "cameras.json");
    if (!camerasConfigFilename.empty())
    {
        camerasConfig = std::make_shared<CamerasConfig>();
        if (!camerasConfig->ImportJson(camerasConfigFilename))
        {
            Log::W("Error loading cameras.json\n");
            camerasConfig.reset();
        }
    }
    else
    {
        Log::D("Could not find cameras.json\n");
    }

    if (camerasConfig)
    {
        cameraPathRenderer = std::make_shared<CameraPathRenderer>();
        if (!cameraPathRenderer->Init(camerasConfig->GetCameraVec()))
        {
            Log::E("CameraPathRenderer Init failed\n");
            return false;
        }
    }

    // search for vr config file
    // for example: if plyFilename is "input.ply", then search for "input_vr.json"
    std::string vrConfigBaseFilename = GetFilenameWithoutExtension(plyFilename) + "_vr.json";
    std::string vrConfigFilename = FindConfigFile(plyFilename, vrConfigBaseFilename);
    if (!vrConfigFilename.empty())
    {
        vrConfig = std::make_shared<VrConfig>();
        if (!vrConfig->ImportJson(vrConfigFilename))
        {
            Log::I("Could not load vr.json\n");
            vrConfig.reset();
        }
    }
    else
    {
        Log::D("Could not find %s\n", vrConfigFilename.c_str());
        // Where we'd like the vr config file to exist.
        vrConfigFilename = MakeVrConfigFilename(plyFilename);
    }

    glm::mat4 flyCamMat(1.0f);
    glm::mat4 floorMat(1.0f);
    if (camerasConfig)
    {
        flyCamMat = camerasConfig->GetCameraVec()[cameraIndex].mat;

        // initialize magicCarpet from first camera and estimated floor position.
        if (camerasConfig->GetNumCameras() > 0)
        {
            glm::vec3 floorNormal, floorPos;
            camerasConfig->EstimateFloorPlane(floorNormal, floorPos);
            glm::vec3 floorZ = camerasConfig->GetCameraVec()[0].mat[2];
            glm::vec3 floorY = floorNormal;
            glm::vec3 floorX = glm::cross(floorY, floorZ);
            floorZ = glm::cross(floorX, floorY);

            floorMat = glm::mat4(glm::vec4(floorX, 0.0f),
                                 glm::vec4(floorY, 0.0f),
                                 glm::vec4(floorZ, 0.0f),
                                 glm::vec4(floorPos, 1.0f));
        }
    }

    if (vrConfig)
    {
        floorMat = vrConfig->GetFloorMat();

        if (!camerasConfig)
        {
            glm::vec3 pos = floorMat[3];
            pos += glm::mat3(floorMat) * glm::vec3(0.0f, 1.5f, 0.0f);
            glm::mat4 adjustedFloorMat = floorMat;
            adjustedFloorMat[3] = glm::vec4(pos, 1.0f);
            flyCamMat = adjustedFloorMat;
        }
    }

    glm::vec3 flyCamPos, flyCamScale, floorMatUp;
    glm::quat flyCamRot;
    floorMatUp = glm::vec3(floorMat[1]);
    Decompose(flyCamMat, &flyCamScale, &flyCamRot, &flyCamPos);
    flyCam = std::make_shared<FlyCam>(floorMatUp, flyCamPos, flyCamRot, MOVE_SPEED, ROT_SPEED);

    magicCarpet = std::make_shared<MagicCarpet>(floorMat, MOVE_SPEED);
    if (!magicCarpet->Init(isFramebufferSRGBEnabled))
    {
        Log::E("Error initalizing MagicCarpet\n");
        return false;
    }

    std::string pointCloudFilename = FindConfigFile(plyFilename, "input.ply");
    if (!pointCloudFilename.empty())
    {
        pointCloud = LoadPointCloud(pointCloudFilename, isFramebufferSRGBEnabled);
        if (!pointCloud)
        {
            Log::E("Error loading PointCloud\n");
            return false;
        }

        pointRenderer = std::make_shared<PointRenderer>();
        if (!pointRenderer->Init(pointCloud, isFramebufferSRGBEnabled))
        {
            Log::E("Error initializing point renderer!\n");
            return false;
        }
    }
    else
    {
        Log::D("Could not find input.ply\n");
    }

    gaussianCloud = LoadGaussianCloud(plyFilename, opt);
    if (!gaussianCloud)
    {
        Log::E("Error loading GaussianCloud\n");
        return false;
    }

    if (opt.maxSplats > 0 && gaussianCloud->GetNumGaussians() > opt.maxSplats)
    {
        const size_t beforeCount = gaussianCloud->GetNumGaussians();
        glm::vec3 focalPoint = glm::vec3(flyCam->GetCameraMat()[3]);
        gaussianCloud->PruneSplats(focalPoint, opt.maxSplats);
        Log::I("Pruned GaussianCloud from %zu to %zu splats (--max-splats=%u)\n",
               beforeCount, gaussianCloud->GetNumGaussians(), opt.maxSplats);
    }

    splatRenderer = std::make_shared<SplatRenderer>();
#if __ANDROID__
    bool useRgcSortOverride = true;
#else
    bool useRgcSortOverride = false;
#endif
    if (!splatRenderer->Init(gaussianCloud, isFramebufferSRGBEnabled, useRgcSortOverride))
    {
        Log::E("Error initializing splat renderer!\n");
        return false;
    }

    xtionCamera = std::make_shared<XtionCamera>();
    xtionCamera->Init();

    depthOverlayRenderer = std::make_shared<DepthOverlayRenderer>();
    if (!depthOverlayRenderer->Init())
    {
        Log::E("Error initializing DepthOverlayRenderer!\n");
        return false;
    }

    poseRenderer = std::make_shared<PoseRenderer>();
    if (!poseRenderer->Init())
    {
        Log::E("Error initializing PoseRenderer!\n");
        return false;
    }

    depthPoseDetector = std::make_shared<DepthPoseDetector>();

    // Load saved <scene>_xtion_calib.json if present; otherwise align to initial FlyCam pose.
    std::string xtionCalibBase = GetFilenameWithoutExtension(plyFilename) + "_xtion_calib.json";
    std::string foundCalib = FindConfigFile(plyFilename, xtionCalibBase);
    xtionCalibFilename = foundCalib.empty() ? MakeXtionCalibFilename(plyFilename) : foundCalib;
    if (!foundCalib.empty() && xtionTransformConfig.LoadJson(foundCalib))
    {
        xtionCalibSaved = true;
        Log::I("Loaded Xtion calibration from \"%s\"\n", foundCalib.c_str());
    }
    else
    {
        xtionTransformConfig.AlignToCamera(flyCam->GetCameraMat());
        xtionCalibSaved = false;
    }
    SyncXtionTransform();

    audioAnalyzer = std::make_shared<AudioAnalyzer>();
    audioAnalyzer->SetInputChannel(static_cast<AudioInputChannel>(opt.audioChannel));
    audioAnalyzer->SetNoiseGate(opt.audioNoiseGate);
    audioAnalyzer->SetHighPassHz(opt.audioHighPassHz);
    // Audio capture is initialized lazily when the user enables audio reactivity ('r' or '\'),
    // keeping .ply-only startup completely clean with zero PulseAudio overhead.
    UpdateAudioModulation();

    cameraTour = std::make_shared<CameraTour>();
    std::string tourBase = GetFilenameWithoutExtension(plyFilename) + "_tour.json";
    std::string foundTour = FindConfigFile(plyFilename, tourBase);
    cameraTourFilename = foundTour.empty() ? MakeCameraTourFilename(plyFilename) : foundTour;
    if (!foundTour.empty() && cameraTour->LoadJson(foundTour))
    {
        Log::I("Loaded %zu camera tour viewpoints from \"%s\"\n",
               cameraTour->GetViewpointCount(), foundTour.c_str());
    }

    if (opt.vrMode)
    {
        desktopProgram = std::make_shared<Program>();
        std::string defines = "#define USE_SUPERSAMPLING\n";
        desktopProgram->AddMacro("DEFINES", defines);
        if (!desktopProgram->LoadVertFrag("shader/desktop_vert.glsl", "shader/desktop_frag.glsl"))
        {
            Log::E("Error loading desktop shader!\n");
            return 1;
        }

        xrBuddy->SetRenderCallback([this](
            const glm::mat4& projMat, const glm::mat4& eyeMat,
            const glm::vec4& viewport, const glm::vec2& nearFar, int viewNum)
        {
            Clear(glm::ivec2(0, 0), false);

            glm::mat4 fullEyeMat = magicCarpet->GetCarpetMat() * eyeMat;

            if (opt.drawDebug)
            {
                debugRenderer->Render(fullEyeMat, projMat, viewport, nearFar);
            }

            if (cameraPathRenderer)
            {
                cameraPathRenderer->SetShowCameras(opt.drawCameraFrustums);
                cameraPathRenderer->SetShowPath(opt.drawCameraPath);
                cameraPathRenderer->Render(fullEyeMat, projMat, viewport, nearFar);
            }

            if (opt.drawCarpet)
            {
                magicCarpet->Render(fullEyeMat, projMat, viewport, nearFar);
            }

            if (opt.drawPointCloud && pointRenderer)
            {
                pointRenderer->Render(fullEyeMat, projMat, viewport, nearFar);
            }
            else
            {
                if (viewNum == 0)
                {
                    UpdateAudioModulation(0.016f);
                    splatRenderer->Sort(fullEyeMat, projMat, viewport, nearFar);
                }
                splatRenderer->Render(fullEyeMat, projMat, viewport, nearFar);
            }

            if (depthOverlayRenderer)
            {
                if (viewNum == 0 && xtionCamera)
                {
                    depthOverlayRenderer->UpdateFromCamera(*xtionCamera);
                }
                depthOverlayRenderer->Render(fullEyeMat, projMat, viewport, false);
            }

            if (poseRenderer)
            {
                if (viewNum == 0)
                {
                    UpdateDepthPoseDetection();
                }
                poseRenderer->Render(fullEyeMat, projMat);
            }
        });
    }

    if (!opt.vrMode && opt.frameBuffer != Options::FrameBuffer::Default)
    {
        desktopProgram = std::make_shared<Program>();
        if (!desktopProgram->LoadVertFrag("shader/desktop_vert.glsl", "shader/desktop_frag.glsl"))
        {
            Log::E("Error loading desktop shader!\n");
            return 1;
        }
    }

#ifdef USE_SDL
    inputBuddy = std::make_shared<InputBuddy>();

    inputBuddy->OnQuit([this]()
    {
        // forward this back to main
        quitCallback();
    });

    inputBuddy->OnResize([this](int newWidth, int newHeight)
    {
        glViewport(0, 0, newWidth, newHeight);
        resizeCallback(newWidth, newHeight);
    });

    inputBuddy->OnKey(SDLK_ESCAPE, [this](bool down, uint16_t mod)
    {
        quitCallback();
    });

    inputBuddy->OnKey(SDLK_c, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawPointCloud = !opt.drawPointCloud;
        }
    });

    inputBuddy->OnKey(SDLK_n, [this](bool down, uint16_t mod)
    {
        if (down && camerasConfig)
        {
            cameraIndex++;
            if (cameraIndex >= (int)camerasConfig->GetNumCameras())
            {
                cameraIndex -= (int)camerasConfig->GetNumCameras();
            }
            flyCam->SetCameraMat(camerasConfig->GetCameraVec()[cameraIndex].mat);
        }
    });

    inputBuddy->OnKey(SDLK_p, [this](bool down, uint16_t mod)
    {
        if (down && camerasConfig)
        {
            cameraIndex--;
            if (cameraIndex < 0)
            {
                cameraIndex += (int)camerasConfig->GetNumCameras();
            }
            flyCam->SetCameraMat(camerasConfig->GetCameraVec()[cameraIndex].mat);
        }
    });

    inputBuddy->OnKey(SDLK_f, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawCarpet = !opt.drawCarpet;
        }
    });

    inputBuddy->OnKey(SDLK_y, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawCameraFrustums = !opt.drawCameraFrustums;
        }
    });

    inputBuddy->OnKey(SDLK_h, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawCameraPath = !opt.drawCameraPath;
        }
    });

    inputBuddy->OnKey(SDLK_o, [this](bool down, uint16_t mod)
    {
        if (down && depthOverlayRenderer)
        {
            DepthOverlayMode nextMode = depthOverlayRenderer->CycleMode();
            Log::I("Depth overlay mode: %s\n", DepthOverlayRenderer::GetModeName(nextMode));
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_v, [this](bool down, uint16_t mod)
    {
        if (down && poseRenderer)
        {
            bool vis = poseRenderer->ToggleEnabled();
            Log::I("Pose skeleton: %s\n", vis ? "ON" : "OFF");
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_z, [this](bool down, uint16_t mod)
    {
        if (down && poseRenderer)
        {
            bool dt = poseRenderer->ToggleDepthTest();
            Log::I("Pose skeleton depth test: %s\n", dt ? "ON (occluded)" : "OFF (always visible)");
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F2, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawXtionHud = !opt.drawXtionHud;
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F3, [this](bool down, uint16_t mod)
    {
        if (down && depthOverlayRenderer)
        {
            if (!xtionCamera || !xtionCamera->isConnected())
            {
                depthOverlayRenderer->SetPointCloudVisible(false);
                Log::I("Xtion 3D point cloud: no camera connected (press F4 for mockup stream)\n");
            }
            else
            {
                const bool visible = depthOverlayRenderer->TogglePointCloud();
                Log::I("Xtion 3D point cloud: %s\n", visible ? "ON" : "OFF");
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F4, [this](bool down, uint16_t mod)
    {
        if (down && xtionCamera && depthOverlayRenderer)
        {
            const bool active = xtionCamera->ToggleMockup();
            if (active)
            {
                // Auto-enable 3D point cloud + 2D HUD PiP so the mockup depth image is immediately visible
                if (depthOverlayRenderer->GetMode() == DepthOverlayMode::Off)
                {
                    depthOverlayRenderer->SetMode(DepthOverlayMode::Both);
                }
            }
            else if (!xtionCamera->IsHardwareConnected())
            {
                depthOverlayRenderer->ClearFrame();
                depthOverlayRenderer->SetMode(DepthOverlayMode::Off);
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F5, [this](bool down, uint16_t mod)
    {
        if (down && !xtionCalibFilename.empty())
        {
            if (xtionTransformConfig.SaveJson(xtionCalibFilename))
            {
                xtionCalibSaved = true;
                Log::I("Saved Xtion calibration to \"%s\"\n", xtionCalibFilename.c_str());
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F6, [this](bool down, uint16_t mod)
    {
        if (down && !xtionCalibFilename.empty())
        {
            if (xtionTransformConfig.LoadJson(xtionCalibFilename))
            {
                xtionCalibSaved = true;
                SyncXtionTransform();
                Log::I("Reloaded Xtion calibration from \"%s\"\n", xtionCalibFilename.c_str());
            }
            else
            {
                Log::W("No saved Xtion calibration found at \"%s\"\n", xtionCalibFilename.c_str());
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F7, [this](bool down, uint16_t mod)
    {
        if (down && depthOverlayRenderer)
        {
            const bool full = depthOverlayRenderer->ToggleHudFullscreen();
            // Ensure 2D HUD is visible when switching to fullscreen alignment overlay
            if (full && xtionCamera && xtionCamera->isConnected())
            {
                const auto m = depthOverlayRenderer->GetMode();
                if (m == DepthOverlayMode::Off)
                {
                    depthOverlayRenderer->SetMode(DepthOverlayMode::Hud2D);
                }
                else if (m == DepthOverlayMode::PointCloud3D)
                {
                    depthOverlayRenderer->SetMode(DepthOverlayMode::Both);
                }
            }
            Log::I("Depth 2D HUD layout: %s\n", full ? "Full-Screen Alignment Overlay" : "Corner PiP");
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F8, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawXtionFrustum = !opt.drawXtionFrustum;
            Log::I("Xtion camera frustum gizmo: %s\n", opt.drawXtionFrustum ? "ON" : "OFF");
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F9, [this](bool down, uint16_t mod)
    {
        if (down && depthPoseDetector && poseRenderer)
        {
            opt.depthPoseDetection = !opt.depthPoseDetection;
            depthPoseDetector->Reset();
            lastPoseDepthFrameId = 0;
            depthPoseDetected = false;

            if (opt.depthPoseDetection)
            {
                poseRenderer->ClearSkeleton();
                poseRenderer->SetEnabled(true);
                if (!xtionCamera || !xtionCamera->isConnected())
                {
                    Log::I("Depth pose detection: ON (waiting for Xtion camera or press F4 for mockup stream)\n");
                }
                else
                {
                    Log::I("Depth pose detection: ON\n");
                }
            }
            else
            {
                poseRenderer->LoadTestSkeleton();
                poseRenderer->SetEnabled(false);
                Log::I("Depth pose detection: OFF\n");
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_F10, [this](bool down, uint16_t mod)
    {
        if (down && depthOverlayRenderer)
        {
            const bool depthVisible = depthOverlayRenderer->ToggleAllDepthVisuals();
            if (!depthVisible && poseRenderer)
            {
                // Entering Pose-Only mode: hide depth visuals while keeping pose visible
                // (and auto-enable live depth pose detection if a depth camera/mockup is active).
                poseRenderer->SetEnabled(true);
                if (!opt.depthPoseDetection && xtionCamera && xtionCamera->isConnected() && depthPoseDetector)
                {
                    opt.depthPoseDetection = true;
                    depthPoseDetector->Reset();
                    lastPoseDepthFrameId = 0;
                    depthPoseDetected = false;
                    poseRenderer->ClearSkeleton();
                }
                Log::I("Depth visuals: OFF (Pose-only mode active)\n");
            }
            else
            {
                Log::I("Depth visuals: ON (%s)\n", DepthOverlayRenderer::GetModeName(depthOverlayRenderer->GetMode()));
            }
            UpdateXtionHudText();
        }
    });

    // Live Xtion modelTransform (T_splat_from_cam) calibration hotkeys
    auto adjustTranslation = [this](const glm::vec3& axis, uint16_t mod)
    {
        const float step = (mod & KMOD_SHIFT) ? 0.01f : 0.05f;
        xtionTransformConfig.translation += axis * step;
        xtionCalibSaved = false;
        SyncXtionTransform();
    };
    auto adjustRotation = [this](const glm::vec3& axisDeg, uint16_t mod)
    {
        const float step = (mod & KMOD_SHIFT) ? 1.0f : 5.0f;
        xtionTransformConfig.rotationDeg += axisDeg * step;
        xtionCalibSaved = false;
        SyncXtionTransform();
    };

    inputBuddy->OnKey(SDLK_j, [adjustTranslation](bool down, uint16_t mod) { if (down) adjustTranslation(glm::vec3(-1.0f, 0.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_l, [adjustTranslation](bool down, uint16_t mod) { if (down) adjustTranslation(glm::vec3( 1.0f, 0.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_u, [adjustTranslation](bool down, uint16_t mod) { if (down) adjustTranslation(glm::vec3( 0.0f, 1.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_m, [adjustTranslation](bool down, uint16_t mod) { if (down) adjustTranslation(glm::vec3( 0.0f,-1.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_i, [adjustTranslation](bool down, uint16_t mod) { if (down) adjustTranslation(glm::vec3( 0.0f, 0.0f,-1.0f), mod); });
    inputBuddy->OnKey(SDLK_k, [adjustTranslation](bool down, uint16_t mod) { if (down) adjustTranslation(glm::vec3( 0.0f, 0.0f, 1.0f), mod); });

    inputBuddy->OnKey(SDLK_1, [adjustRotation](bool down, uint16_t mod) { if (down) adjustRotation(glm::vec3(-1.0f, 0.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_2, [adjustRotation](bool down, uint16_t mod) { if (down) adjustRotation(glm::vec3( 1.0f, 0.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_3, [adjustRotation](bool down, uint16_t mod) { if (down) adjustRotation(glm::vec3( 0.0f,-1.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_4, [adjustRotation](bool down, uint16_t mod) { if (down) adjustRotation(glm::vec3( 0.0f, 1.0f, 0.0f), mod); });
    inputBuddy->OnKey(SDLK_5, [adjustRotation](bool down, uint16_t mod) { if (down) adjustRotation(glm::vec3( 0.0f, 0.0f,-1.0f), mod); });
    inputBuddy->OnKey(SDLK_6, [adjustRotation](bool down, uint16_t mod) { if (down) adjustRotation(glm::vec3( 0.0f, 0.0f, 1.0f), mod); });

    inputBuddy->OnKey(SDLK_MINUS, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            const float factor = (mod & KMOD_SHIFT) ? 0.99f : 0.95f;
            xtionTransformConfig.scale = std::max(0.05f, xtionTransformConfig.scale * factor);
            xtionCalibSaved = false;
            SyncXtionTransform();
        }
    });

    inputBuddy->OnKey(SDLK_EQUALS, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            const float factor = (mod & KMOD_SHIFT) ? 1.01f : 1.05f;
            xtionTransformConfig.scale = std::min(20.0f, xtionTransformConfig.scale * factor);
            xtionCalibSaved = false;
            SyncXtionTransform();
        }
    });

    inputBuddy->OnKey(SDLK_0, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            xtionTransformConfig.Reset();
            xtionCalibSaved = false;
            SyncXtionTransform();
            Log::I("Xtion modelTransform reset to default\n");
        }
    });

    inputBuddy->OnKey(SDLK_b, [this](bool down, uint16_t mod)
    {
        if (down && flyCam)
        {
            xtionTransformConfig.AlignToCamera(flyCam->GetCameraMat());
            xtionCalibSaved = false;
            SyncXtionTransform();
            Log::I("Xtion modelTransform aligned to current camera\n");
        }
    });

    inputBuddy->OnKey(SDLK_x, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            const auto& t = xtionTransformConfig.translation;
            const auto& r = xtionTransformConfig.rotationDeg;
            fprintf(stdout, "XtionTransformConfig: T=(%.3f, %.3f, %.3f) R_pyr=(%.1f, %.1f, %.1f) S=%.3f\n",
                    t.x, t.y, t.z, r.x, r.y, r.z, xtionTransformConfig.scale);
            PrintMat(xtionTransformConfig.ToMatrix(), "T_splat_from_cam");
        }
    });

    // Audio-reactive splat modulation hotkeys
    inputBuddy->OnKey(SDLK_r, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            const int prevMode = audioModMode;
            audioModMode = (audioModMode + 1) % 5;
            if (audioModMode != 0)
            {
                EnsureAudioInitialized();
            }
            const bool entering3View =
                (audioModMode == static_cast<int>(SplatRenderer::AudioModulationMode::TransientMorph) ||
                 audioModMode == static_cast<int>(SplatRenderer::AudioModulationMode::TransientMorphComplement));
            const bool was3View =
                (prevMode == static_cast<int>(SplatRenderer::AudioModulationMode::TransientMorph) ||
                 prevMode == static_cast<int>(SplatRenderer::AudioModulationMode::TransientMorphComplement));
            if (entering3View && !was3View)
            {
                audioWindow5s.clear();
                recentHitTimes5s.clear();
                audioClockSec = 0.0f;
                lastHitTimeSec = -10.0f;
                phraseHitCount = 0;
                phraseIntensityLevel = 0.0f;
                beatGlobalEnv = 0.0f;
                beatPerGaussEnv = 0.0f;
                beatIntensityBoost = 0.0f;
                morphGlobalWeight = 0.0f;
                morphPerGaussWeight = 0.0f;
            }
            auto modeEnum = static_cast<SplatRenderer::AudioModulationMode>(audioModMode);
            Log::I("Audio reactivity mode: %s (intensity=%.2f, capturing=%s)\n",
                   SplatRenderer::GetAudioModeName(modeEnum),
                   audioIntensity,
                   (audioAnalyzer && audioAnalyzer->IsCapturing()) ? "yes" : "no");
            UpdateAudioModulation(0.0f);
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_LEFTBRACKET, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            const float step = (mod & KMOD_SHIFT) ? 0.05f : 0.20f;
            audioIntensity = std::max(0.10f, audioIntensity - step);
            Log::I("Audio intensity: %.2f\n", audioIntensity);
            UpdateAudioModulation();
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_RIGHTBRACKET, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            const float step = (mod & KMOD_SHIFT) ? 0.05f : 0.25f;
            audioIntensity = std::min(8.00f, audioIntensity + step);
            Log::I("Audio intensity: %.2f\n", audioIntensity);
            UpdateAudioModulation();
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_BACKSLASH, [this](bool down, uint16_t mod)
    {
        if (down && audioAnalyzer)
        {
            EnsureAudioInitialized();
            if (!audioAnalyzer->CycleDevice())
            {
                Log::W("AudioAnalyzer: no audio devices available to cycle.\n");
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_QUOTE, [this](bool down, uint16_t mod)
    {
        if (down && audioAnalyzer)
        {
            audioAnalyzer->CycleInputChannel();
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_PAGEUP, [this](bool down, uint16_t mod)
    {
        if (down && audioAnalyzer)
        {
            float g = opt.audioNoiseGate;
            if (g < 0.00005f) g = 0.0001f;
            else g = std::min(0.25f, g * ((mod & KMOD_SHIFT) ? 1.12f : 1.40f));
            opt.audioNoiseGate = g;
            audioAnalyzer->SetNoiseGate(g);
            Log::I("Audio noise threshold: %.5f\n", g);
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_PAGEDOWN, [this](bool down, uint16_t mod)
    {
        if (down && audioAnalyzer)
        {
            float g = opt.audioNoiseGate * ((mod & KMOD_SHIFT) ? 0.88f : 0.70f);
            if (g < 0.00004f) g = 0.0f;
            opt.audioNoiseGate = g;
            audioAnalyzer->SetNoiseGate(g);
            Log::I("Audio noise threshold: %.5f%s\n", g, (g == 0.0f) ? " (OFF)" : "");
            UpdateXtionHudText();
        }
    });

    // Rhythm-driven camera viewpoint tour hotkeys
    inputBuddy->OnKey(SDLK_7, [this](bool down, uint16_t mod)
    {
        if (down && cameraTour && flyCam)
        {
            cameraTour->AddViewpoint(flyCam->GetCameraMat());
            Log::I("CameraTour: recorded viewpoint #%zu\n", cameraTour->GetViewpointCount());
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_8, [this](bool down, uint16_t mod)
    {
        if (down && cameraTour)
        {
            if (mod & KMOD_SHIFT)
            {
                cameraTour->Clear();
                Log::I("CameraTour: cleared all viewpoints\n");
            }
            else if (cameraTour->RemoveLastViewpoint())
            {
                Log::I("CameraTour: removed last viewpoint (%zu remaining)\n", cameraTour->GetViewpointCount());
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_9, [this](bool down, uint16_t mod)
    {
        if (down && cameraTour)
        {
            if (!cameraTour->IsPlaying() && cameraTour->GetViewpointCount() < 2)
            {
                Log::I("CameraTour: record at least 2 viewpoints with [7] before playing\n");
            }
            else
            {
                if (!cameraTour->IsPlaying())
                {
                    // Lazily initialize audio so rhythm detection can drive camera velocity
                    EnsureAudioInitialized();
                }
                const bool playing = cameraTour->TogglePlay();
                Log::I("CameraTour: %s (%zu viewpoints)\n",
                       playing ? "PLAYING (rhythm-driven)" : "PAUSED",
                       cameraTour->GetViewpointCount());
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_COMMA, [this](bool down, uint16_t mod)
    {
        if (down && cameraTour)
        {
            cameraTour->SetBaseSpeed(std::max(0.08f, cameraTour->GetBaseSpeed() * 0.80f));
            Log::I("CameraTour base speed: %.2f\n", cameraTour->GetBaseSpeed());
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_PERIOD, [this](bool down, uint16_t mod)
    {
        if (down && cameraTour)
        {
            cameraTour->SetBaseSpeed(std::min(4.00f, cameraTour->GetBaseSpeed() * 1.25f));
            Log::I("CameraTour base speed: %.2f\n", cameraTour->GetBaseSpeed());
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_SEMICOLON, [this](bool down, uint16_t mod)
    {
        if (down && cameraTour && !cameraTourFilename.empty())
        {
            if (mod & KMOD_SHIFT)
            {
                if (cameraTour->LoadJson(cameraTourFilename))
                {
                    Log::I("CameraTour: reloaded %zu viewpoints from \"%s\"\n",
                           cameraTour->GetViewpointCount(), cameraTourFilename.c_str());
                }
                else
                {
                    Log::W("CameraTour: could not load \"%s\"\n", cameraTourFilename.c_str());
                }
            }
            else
            {
                if (cameraTour->GetViewpointCount() == 0)
                {
                    Log::W("CameraTour: no viewpoints recorded yet to save\n");
                }
                else if (cameraTour->SaveJson(cameraTourFilename))
                {
                    Log::I("CameraTour: saved %zu viewpoints to \"%s\"\n",
                           cameraTour->GetViewpointCount(), cameraTourFilename.c_str());
                }
            }
            UpdateXtionHudText();
        }
    });

    inputBuddy->OnKey(SDLK_RETURN, [this, vrConfigFilename](bool down, uint16_t mod)
    {
        if (down)
        {
            if (!vrConfig)
            {
                vrConfig = std::make_shared<VrConfig>();
            }

            if (opt.vrMode)
            {
                vrConfig->SetFloorMat(magicCarpet->GetCarpetMat());
            }
            else
            {
                glm::mat4 headMat = flyCam->GetCameraMat();
                glm::vec3 pos = headMat[3];
                pos -= glm::mat3(headMat) * glm::vec3(0.0f, 1.5f, 0.0f);
                glm::mat4 floorMat = headMat;
                floorMat[3] = glm::vec4(pos, 1.0f);
                vrConfig->SetFloorMat(floorMat);
            }

            if (vrConfig->ExportJson(vrConfigFilename))
            {
                Log::I("Wrote \"%s\"\n", vrConfigFilename.c_str());
            }
            else
            {
                Log::E("Writing \"%s\" failed\n", vrConfigFilename.c_str());
            }
        }
    });

    inputBuddy->OnKey(SDLK_F1, [this](bool down, uint16_t mod)
    {
        if (down)
        {
            opt.drawFps = !opt.drawFps;
            if (!opt.drawFps && fpsText != 0)
            {
                textRenderer->RemoveText(fpsText);
                fpsText = 0;
            }
            else if (opt.drawFps && fpsText == 0)
            {
                std::string text = (lastFps > 0.0f) ? ("fps: " + std::to_string((int)lastFps)) : "fps:";
                fpsText = textRenderer->AddScreenTextWithDropShadow(glm::ivec2(0, 0), (int)TEXT_NUM_ROWS, WHITE, BLACK, text);
            }
            Log::I("FPS counter: %s\n", opt.drawFps ? "ON" : "OFF");
        }
    });

    inputBuddy->OnKey(SDLK_a, [this](bool down, uint16_t mod)
    {
        virtualLeftStick.x += down ? -1.0f : 1.0f;
    });

    inputBuddy->OnKey(SDLK_d, [this](bool down, uint16_t mod)
    {
        virtualLeftStick.x += down ? 1.0f : -1.0f;
    });

    inputBuddy->OnKey(SDLK_w, [this](bool down, uint16_t mod)
    {
        virtualLeftStick.y += down ? 1.0f : -1.0f;
    });

    inputBuddy->OnKey(SDLK_s, [this](bool down, uint16_t mod)
    {
        virtualLeftStick.y += down ? -1.0f : 1.0f;
    });

    inputBuddy->OnKey(SDLK_LEFT, [this](bool down, uint16_t mod)
    {
        virtualRightStick.x += down ? -1.0f : 1.0f;
    });

    inputBuddy->OnKey(SDLK_RIGHT, [this](bool down, uint16_t mod)
    {
        virtualRightStick.x += down ? 1.0f : -1.0f;
    });

    inputBuddy->OnKey(SDLK_UP, [this](bool down, uint16_t mod)
    {
        virtualRightStick.y += down ? 1.0f : -1.0f;
    });

    inputBuddy->OnKey(SDLK_DOWN, [this](bool down, uint16_t mod)
    {
        virtualRightStick.y += down ? -1.0f : 1.0f;
    });

    inputBuddy->OnKey(SDLK_q, [this](bool down, uint16_t mod)
    {
        virtualRoll += down ? -1.0f : 1.0f;
    });

    inputBuddy->OnKey(SDLK_e, [this](bool down, uint16_t mod)
    {
        virtualRoll += down ? 1.0f : -1.0f;
    });

    inputBuddy->OnKey(SDLK_t, [this](bool down, uint16_t mod)
    {
        virtualUp += down ? 1.0f : -1.0f;
    });

    inputBuddy->OnKey(SDLK_g, [this](bool down, uint16_t mod)
    {
        virtualUp += down ? -1.0f : 1.0f;
    });

    inputBuddy->OnMouseButton([this](uint8_t button, bool down, glm::ivec2 pos)
    {
        if (button == 1 || button == 3) // left or right button drag for look
        {
            if (mouseLook != down)
            {
                inputBuddy->SetRelativeMouseMode(down);
                lastMousePos = pos;
            }
            mouseLook = down;
        }
    });

    inputBuddy->OnMouseMotion([this](glm::ivec2 pos, glm::ivec2 rel)
    {
        if (mouseLook)
        {
            const float MOUSE_SENSITIVITY = 0.0025f;
#ifdef __linux__
            // On WSLg relative mouse mode is bypassed to avoid Weston pointer-lock crashes,
            // so compute smooth drag delta from absolute window coordinates.
            glm::ivec2 delta = (getenv("WSL_DISTRO_NAME") != nullptr || getenv("WSL_INTEROP") != nullptr)
                                   ? (pos - lastMousePos)
                                   : rel;
            lastMousePos = pos;
#else
            glm::ivec2 delta = rel;
            (void)pos;
#endif
            mouseLookStick.x += delta.x * MOUSE_SENSITIVITY;
            mouseLookStick.y -= delta.y * MOUSE_SENSITIVITY;
        }
    });
#endif // USE_SDL

    if (opt.drawFps)
    {
        fpsText = textRenderer->AddScreenTextWithDropShadow(glm::ivec2(0, 0), (int)TEXT_NUM_ROWS, WHITE, BLACK, "fps:");
    }
    else
    {
        fpsText = 0;
    }
    UpdateXtionHudText();

    return true;
}

void App::SyncXtionTransform()
{
    const glm::mat4 m = xtionTransformConfig.ToMatrix();
    if (depthOverlayRenderer)
    {
        depthOverlayRenderer->SetModelTransform(m);
    }
    if (poseRenderer)
    {
        poseRenderer->SetModelTransform(m);
    }
    UpdateXtionHudText();
}

void App::UpdateXtionHudText()
{
    if (!textRenderer)
    {
        return;
    }
    if (xtionHudText != 0)
    {
        textRenderer->RemoveText(xtionHudText);
        xtionHudText = 0;
    }
    if (!opt.drawXtionHud)
    {
        return;
    }

    const char* depthModeStr = depthOverlayRenderer
                                   ? DepthOverlayRenderer::GetModeName(depthOverlayRenderer->GetMode())
                                   : "N/A";
    const char* camStr = "NoCam";
    if (xtionCamera)
    {
        if (xtionCamera->IsMockupActive())
        {
            camStr = "Mockup";
        }
        else if (xtionCamera->IsHardwareConnected())
        {
            camStr = "Live";
        }
    }
    const char* calibTag = xtionCalibSaved ? "Saved" : "Unsaved";
    const char* hudStyleTag = (depthOverlayRenderer && depthOverlayRenderer->IsHudFullscreen()) ? "Full" : "PiP";
    const char* poseStr = "Off";
    if (opt.depthPoseDetection)
    {
        poseStr = depthPoseDetected ? "Detect" : "Search";
    }
    else if (poseRenderer && poseRenderer->IsEnabled())
    {
        poseStr = poseRenderer->IsUsingTestSkeleton() ? "Test" : "Live";
    }
    const char* poseDepthStr = (poseRenderer && poseRenderer->IsDepthTestEnabled()) ? "Occluded" : "XRay";

    const char* audioModeStr = SplatRenderer::GetAudioModeName(
        static_cast<SplatRenderer::AudioModulationMode>(audioModMode));
    std::string audioDevStr = audioInitAttempted ? "NoAudio" : "Standby (press r)";
    AudioMetrics am{};
    if (audioAnalyzer && audioAnalyzer->IsCapturing())
    {
        audioDevStr = audioAnalyzer->GetActiveDeviceName() + " | " +
                      AudioAnalyzer::GetInputChannelName(audioAnalyzer->GetInputChannel());
        am = audioAnalyzer->GetMetrics();
    }

    char tourLine[160];
    if (cameraTour && cameraTour->IsPlaying())
    {
        std::snprintf(tourLine, sizeof(tourLine),
                      "Tour: PLAY%s (%zu pts, seg %d, spd=%.2f, vel=%.2fx, ~%.0fbpm)",
                      cameraTour->HasLookOffset() ? "+LOOK" : "",
                      cameraTour->GetViewpointCount(),
                      cameraTour->GetCurrentSegment() + 1,
                      cameraTour->GetBaseSpeed(),
                      cameraTour->GetCurrentVelocityMultiplier(),
                      cameraTour->GetEstimatedBpm());
    }
    else
    {
        std::snprintf(tourLine, sizeof(tourLine),
                      "Tour: IDLE (%zu pts, spd=%.2f)",
                      cameraTour ? cameraTour->GetViewpointCount() : 0,
                      cameraTour ? cameraTour->GetBaseSpeed() : 0.0f);
    }

    const char* controlsHelp =
        "\n--- Controls (F2 hide) ---\n"
        "Depth: [o] Mode  [F3] 3D Cloud  [F4] Mockup  [F7] PiP/Full  [F8] Frustum\n"
        "Pose:  [F9] Live Detect  [F10] Pose-Only  [v] Test Skel  [z] DepthTest\n"
        "Calib: [j/l u/m i/k] Move  [1-6] Pitch/Yaw/Roll  [-/=] Scale  [Shift]=Fine\n"
        "       [b] AlignCam  [0] Reset  [F5/F6] Save/Load  [x] PrintMat\n"
        "Audio: [r] Mode  [[/]] Gain  [\\] Src/Demo  ['] Ch  [PgUp/PgDn] NoiseGate\n"
        "Tour:  [7] RecPt  [8/Sh+8] Undo/Clr  [9] Play/Pause  [,/.] Spd  [;/Sh+;] Save/Ld\n"
        "Move:  [WASD] Fly  [T/G] Up/Dn  [Q/E] Roll  [Drag/Arrows] Look  [F1] FPS";

    const char* gateStateStr = (!audioAnalyzer || !audioAnalyzer->IsCapturing())
                                   ? "OFF"
                                   : (am.aboveGate ? "OPEN" : "GATED");

    char buf[1280];
    const float hpfHz = audioAnalyzer ? audioAnalyzer->GetHighPassHz() : opt.audioHighPassHz;
    const bool is3ViewHud =
        (audioModMode == static_cast<int>(SplatRenderer::AudioModulationMode::TransientMorph) ||
         audioModMode == static_cast<int>(SplatRenderer::AudioModulationMode::TransientMorphComplement));
    if (is3ViewHud)
    {
        const float normalW = std::max(0.0f, 1.0f - std::clamp(morphGlobalWeight + morphPerGaussWeight, 0.0f, 1.0f));
        const float estBpm = (estimatedBeatPeriodSec > 0.1f) ? (60.0f / estimatedBeatPeriodSec) : 0.0f;
        std::snprintf(buf, sizeof(buf),
                      "Xtion[%s]: %s(%s) | Pose: %s(%s) | Calib:%s\nT(%.2f,%.2f,%.2f) R(%.0f,%.0f,%.0f) S(%.2f)\nAudio: %s N=%.2f G=%.2f P=%.2f I=%.2fx [%s]\n5sWin: hits=%zu ~%.0fbpm | HPF=%.0fHz Gate=%.4f(%s) | TrBM=%.2f L=%.2f M=%.2f\n%s%s",
                      camStr, depthModeStr, hudStyleTag, poseStr, poseDepthStr, calibTag,
                      xtionTransformConfig.translation.x,
                      xtionTransformConfig.translation.y,
                      xtionTransformConfig.translation.z,
                      xtionTransformConfig.rotationDeg.x,
                      xtionTransformConfig.rotationDeg.y,
                      xtionTransformConfig.rotationDeg.z,
                      xtionTransformConfig.scale,
                      audioModeStr, normalW, morphGlobalWeight, morphPerGaussWeight,
                      effectiveAudioIntensity, audioDevStr.c_str(),
                      recentHitTimes5s.size(), estBpm,
                      hpfHz, opt.audioNoiseGate, gateStateStr,
                      am.transient, am.low, am.mid,
                      tourLine,
                      controlsHelp);
    }
    else
    {
        std::snprintf(buf, sizeof(buf),
                      "Xtion[%s]: %s(%s) | Pose: %s(%s) | Calib:%s\nT(%.2f,%.2f,%.2f) R(%.0f,%.0f,%.0f) S(%.2f)\nAudio: %s x%.2f [%s]\nHPF=%.0fHz Gate=%.4f Raw=%.4f(%s) | TrBM=%.2f L=%.2f M=%.2f H=%.2f\n%s%s",
                      camStr, depthModeStr, hudStyleTag, poseStr, poseDepthStr, calibTag,
                      xtionTransformConfig.translation.x,
                      xtionTransformConfig.translation.y,
                      xtionTransformConfig.translation.z,
                      xtionTransformConfig.rotationDeg.x,
                      xtionTransformConfig.rotationDeg.y,
                      xtionTransformConfig.rotationDeg.z,
                      xtionTransformConfig.scale,
                      audioModeStr, audioIntensity, audioDevStr.c_str(),
                      hpfHz, opt.audioNoiseGate, am.rawRms, gateStateStr,
                      am.transient, am.low, am.mid, am.high,
                      tourLine,
                      controlsHelp);
    }

    xtionHudText = textRenderer->AddScreenTextWithDropShadow(glm::ivec2(0, 2), 42, WHITE, BLACK, buf);
}

void App::DrawXtionFrustumGizmo()
{
    if (!debugRenderer || !opt.drawXtionFrustum)
    {
        return;
    }

    const glm::mat4 m = xtionTransformConfig.ToMatrix();
    auto xform = [&](const glm::vec3& pCam) -> glm::vec3
    {
        return glm::vec3(m * glm::vec4(pCam, 1.0f));
    };

    // Xtion camera origin & RGB local axes (+X right red, +Y down green, +Z forward blue)
    const glm::vec3 origin = xform(glm::vec3(0.0f));
    debugRenderer->Line(origin, xform(glm::vec3(0.25f, 0.0f, 0.0f)), glm::vec3(1.0f, 0.2f, 0.2f));
    debugRenderer->Line(origin, xform(glm::vec3(0.0f, 0.25f, 0.0f)), glm::vec3(0.2f, 1.0f, 0.2f));
    debugRenderer->Line(origin, xform(glm::vec3(0.0f, 0.0f, 0.25f)), glm::vec3(0.2f, 0.6f, 1.0f));

    // Wireframe depth frustum using active Xtion intrinsics (near=0.45m, far=3.45m)
    XtionCamera::DepthIntrinsics intr;
    if (xtionCamera)
    {
        intr = xtionCamera->getIntrinsics();
    }
    const float w = 640.0f;
    const float h = 480.0f;
    const float zNear = 0.45f;
    const float zFar = 3.45f;

    auto cornerAt = [&](float u, float v, float z) -> glm::vec3
    {
        float x = (u - intr.cx) * z / std::max(intr.fx, 1.0f);
        float y = (v - intr.cy) * z / std::max(intr.fy, 1.0f);
        return xform(glm::vec3(x, y, z));
    };

    const glm::vec3 nTL = cornerAt(0, 0, zNear);
    const glm::vec3 nTR = cornerAt(w, 0, zNear);
    const glm::vec3 nBR = cornerAt(w, h, zNear);
    const glm::vec3 nBL = cornerAt(0, h, zNear);

    const glm::vec3 fTL = cornerAt(0, 0, zFar);
    const glm::vec3 fTR = cornerAt(w, 0, zFar);
    const glm::vec3 fBR = cornerAt(w, h, zFar);
    const glm::vec3 fBL = cornerAt(0, h, zFar);

    const glm::vec3 cyan(0.15f, 0.90f, 1.0f);
    const glm::vec3 yellow(1.0f, 0.85f, 0.15f);

    // Near rectangle (yellow)
    debugRenderer->Line(nTL, nTR, yellow);
    debugRenderer->Line(nTR, nBR, yellow);
    debugRenderer->Line(nBR, nBL, yellow);
    debugRenderer->Line(nBL, nTL, yellow);

    // Far rectangle (cyan)
    debugRenderer->Line(fTL, fTR, cyan);
    debugRenderer->Line(fTR, fBR, cyan);
    debugRenderer->Line(fBR, fBL, cyan);
    debugRenderer->Line(fBL, fTL, cyan);

    // Frustum rays from origin through near to far
    debugRenderer->Line(origin, fTL, cyan);
    debugRenderer->Line(origin, fTR, cyan);
    debugRenderer->Line(origin, fBR, cyan);
    debugRenderer->Line(origin, fBL, cyan);
}

void App::DrawCameraTourGizmo()
{
    if (!debugRenderer || !cameraTour || cameraTour->IsPlaying() || cameraTour->GetViewpointCount() == 0)
    {
        return;
    }

    const auto& vps = cameraTour->GetViewpoints();
    const glm::vec3 gold(1.0f, 0.80f, 0.15f);
    const glm::vec3 magenta(1.0f, 0.25f, 0.85f);

    // Draw small orientation axes at each recorded viewpoint
    for (const auto& vp : vps)
    {
        const glm::vec3 fwd = vp.rot * glm::vec3(0.0f, 0.0f, -0.25f);
        const glm::vec3 up  = vp.rot * glm::vec3(0.0f, 0.15f, 0.0f);
        debugRenderer->Line(vp.pos, vp.pos + fwd, magenta);
        debugRenderer->Line(vp.pos, vp.pos + up, gold);
    }

    // Draw smooth spline path preview between recorded viewpoints
    if (vps.size() >= 2)
    {
        constexpr int SUBDIVS = 16;
        const int segCount = static_cast<int>(vps.size());
        for (int s = 0; s < segCount; ++s)
        {
            glm::vec3 prevPos = glm::vec3(cameraTour->EvaluatePose(s, 0.0f)[3]);
            for (int k = 1; k <= SUBDIVS; ++k)
            {
                const float t = static_cast<float>(k) / static_cast<float>(SUBDIVS);
                glm::vec3 curPos = glm::vec3(cameraTour->EvaluatePose(s, t)[3]);
                debugRenderer->Line(prevPos, curPos, gold);
                prevPos = curPos;
            }
        }
    }
}

void App::UpdateDepthPoseDetection()
{
    if (!opt.depthPoseDetection || !xtionCamera || !depthPoseDetector || !poseRenderer)
    {
        return;
    }

    if (!xtionCamera->isConnected())
    {
        if (depthPoseDetected)
        {
            depthPoseDetected = false;
            poseRenderer->ClearSkeleton();
        }
        return;
    }

    XtionCamera::DepthFrame frame;
    if (!xtionCamera->getLatestDepthFrameIfNewer(lastPoseDepthFrameId, frame))
    {
        return;
    }
    lastPoseDepthFrameId = frame.frameId;

    DepthPoseDetector::Result res;
    if (depthPoseDetector->Detect(frame, xtionCamera->getIntrinsics(), res) && res.detected)
    {
        poseRenderer->SetSkeleton(res.jointsCamMm, res.bones);
        depthPoseDetected = true;
    }
    else
    {
        poseRenderer->ClearSkeleton();
        depthPoseDetected = false;
    }
}

void App::EnsureAudioInitialized()
{
    if (audioAnalyzer && !audioAnalyzer->IsCapturing())
    {
        audioInitAttempted = true;
        audioAnalyzer->SetInputChannel(static_cast<AudioInputChannel>(opt.audioChannel));
        audioAnalyzer->SetNoiseGate(opt.audioNoiseGate);
        audioAnalyzer->SetHighPassHz(opt.audioHighPassHz);
        audioAnalyzer->Init(opt.audioDevice);
    }
}

void App::UpdateAudioModulation(float dt)
{
    if (!splatRenderer)
    {
        return;
    }

    SplatRenderer::AudioModulationParams params;
    params.intensity = audioIntensity;

    const auto modeEnum = static_cast<SplatRenderer::AudioModulationMode>(audioModMode);
    if (modeEnum != SplatRenderer::AudioModulationMode::Off && audioAnalyzer)
    {
        const AudioMetrics m = audioAnalyzer->GetMetrics();
        if (m.isCapturing)
        {
            params.mode = modeEnum;
            params.transient = m.transient;
            params.low = m.low;
            params.mid = m.mid;
            params.high = m.high;

            if (modeEnum == SplatRenderer::AudioModulationMode::GlobalPulse)
            {
                params.globalWeight = 1.0f;
                params.perGaussWeight = 0.0f;
            }
            else if (modeEnum == SplatRenderer::AudioModulationMode::PerGaussian)
            {
                params.globalWeight = 0.0f;
                params.perGaussWeight = 1.0f;
            }
            else if (modeEnum == SplatRenderer::AudioModulationMode::TransientMorph ||
                     modeEnum == SplatRenderer::AudioModulationMode::TransientMorphComplement)
            {
                const float safeDt = std::clamp(dt, 0.0f, 0.1f);
                audioClockSec += safeDt;

                // 1. Record into rolling 5-second audio window (only sample signal when above mic noise threshold)
                constexpr float WINDOW_SEC = 5.0f;
                const float gatedTransient = m.aboveGate ? m.transient : 0.0f;
                if (m.aboveGate)
                {
                    audioWindow5s.push_back({audioClockSec, gatedTransient, m.low, m.mid, m.high});
                }
                while (!audioWindow5s.empty() && (audioClockSec - audioWindow5s.front().timeSec) > WINDOW_SEC)
                {
                    audioWindow5s.pop_front();
                }
                while (!recentHitTimes5s.empty() && (audioClockSec - recentHitTimes5s.front()) > WINDOW_SEC)
                {
                    recentHitTimes5s.pop_front();
                }

                // 2. Compute 5-second adaptive transient statistics (mean, std, p75, p90, max)
                float winMean = 0.0f;
                float winStd = 0.0f;
                float winP75 = 0.25f;
                float winP90 = 0.45f;
                float winMax = 0.50f;
                if (!audioWindow5s.empty())
                {
                    std::vector<float> trVals;
                    trVals.reserve(audioWindow5s.size());
                    double sum = 0.0;
                    for (const auto& s : audioWindow5s)
                    {
                        trVals.push_back(s.transient);
                        sum += s.transient;
                    }
                    winMean = static_cast<float>(sum / static_cast<double>(trVals.size()));
                    double varSum = 0.0;
                    for (float v : trVals)
                    {
                        const double d = static_cast<double>(v - winMean);
                        varSum += d * d;
                    }
                    winStd = static_cast<float>(std::sqrt(varSum / static_cast<double>(trVals.size())));

                    std::sort(trVals.begin(), trVals.end());
                    const size_t n = trVals.size();
                    winP75 = trVals[(n - 1) * 75 / 100];
                    winP90 = trVals[(n - 1) * 90 / 100];
                    winMax = trVals.back();
                }

                // 3. Detect fitting transients relative to the 5-second rolling window (strictly gated by mic noise threshold)
                const float adaptiveThresh = std::max(0.16f, std::max(winMean + 0.85f * winStd, winP75));
                const float onsetSlope = gatedTransient - prevAudioTransient;
                const float sinceLastHit = audioClockSec - lastHitTimeSec;
                const float minRefractory = std::clamp(estimatedBeatPeriodSec * 0.45f, 0.16f, 0.35f);
                const bool isFittingTransient = m.aboveGate &&
                                                (sinceLastHit >= minRefractory) &&
                                                (onsetSlope > 0.035f) &&
                                                (gatedTransient >= adaptiveThresh);

                if (isFittingTransient)
                {
                    lastHitTimeSec = audioClockSec;
                    recentHitTimes5s.push_back(audioClockSec);

                    // Estimate tempo / beat spacing from median inter-onset interval in the 5s window
                    if (recentHitTimes5s.size() >= 3)
                    {
                        std::vector<float> iois;
                        iois.reserve(recentHitTimes5s.size() - 1);
                        for (size_t i = 1; i < recentHitTimes5s.size(); ++i)
                        {
                            float dtHit = recentHitTimes5s[i] - recentHitTimes5s[i - 1];
                            if (dtHit >= 0.20f && dtHit <= 1.50f)
                            {
                                iois.push_back(dtHit);
                            }
                        }
                        if (!iois.empty())
                        {
                            std::sort(iois.begin(), iois.end());
                            float medianIoi = iois[iois.size() / 2];
                            estimatedBeatPeriodSec += (medianIoi - estimatedBeatPeriodSec) * 0.25f;
                        }
                    }

                    // Normalize hit strength [0..1] against the 5-second window range
                    const float denom = std::max(0.15f, winMax - winMean);
                    const float hitStrength = std::clamp((m.transient - winMean) / denom, 0.25f, 1.0f);
                    const bool isStrongHit = (m.transient >= winP90);

                    // Escalate intensity across successive transients in a phrase, then release cleanly
                    // back toward Normal after peaking so the scene stays recognizable and musical.
                    phraseHitCount++;
                    if (phraseHitCount > 6)
                    {
                        phraseHitCount = 1;
                        phraseIntensityLevel = 0.20f;
                    }
                    else
                    {
                        phraseIntensityLevel = std::min(1.0f, phraseIntensityLevel + (0.18f + 0.16f * hitStrength));
                    }

                    // Snap both Global Bloom and Per-Gaussian envelopes right on the beat!
                    // Bass-heavy hits favor Global Bloom; sharp/high hits push Per-Gaussian higher.
                    const float bassBias = std::clamp(m.low / std::max(0.05f, m.low + m.high), 0.25f, 0.75f);
                    const float gImpulse = std::clamp((0.28f + 0.42f * hitStrength * bassBias) * (0.70f + 0.50f * phraseIntensityLevel), 0.15f, 0.72f);
                    const float pImpulse = std::clamp((0.22f + 0.50f * hitStrength * (1.0f - bassBias * 0.5f)) * (0.60f + 0.65f * phraseIntensityLevel), 0.12f, 0.75f);

                    beatGlobalEnv = std::max(beatGlobalEnv, gImpulse);
                    beatPerGaussEnv = std::max(beatPerGaussEnv, pImpulse);
                    beatIntensityBoost = std::max(beatIntensityBoost, (isStrongHit ? 0.85f : 0.45f) * hitStrength);
                }

                // 4. Tempo-locked decay back toward crisp Normal between beats (snappy & musical)
                const float decayTauG = std::clamp(estimatedBeatPeriodSec * 0.55f, 0.14f, 0.45f);
                const float decayTauP = std::clamp(estimatedBeatPeriodSec * 0.38f, 0.10f, 0.32f);
                const float decayTauBoost = std::clamp(estimatedBeatPeriodSec * 0.35f, 0.09f, 0.28f);

                if (safeDt > 0.0f)
                {
                    beatGlobalEnv *= std::exp(-safeDt / decayTauG);
                    beatPerGaussEnv *= std::exp(-safeDt / decayTauP);
                    beatIntensityBoost *= std::exp(-safeDt / decayTauBoost);

                    // Gently relax phrase escalation during quiet breaks (>1.5s without a hit)
                    if (sinceLastHit > 1.5f)
                    {
                        phraseIntensityLevel *= std::exp(-safeDt / 1.2f);
                        if (sinceLastHit > 3.0f)
                        {
                            phraseHitCount = 0;
                        }
                    }
                }

                // Continuous 3-view blend: keep a subtle baseline presence + snappy beat surges,
                // always leaving Normal view woven in so the splat stays recognizable!
                const float targetG = std::clamp(0.08f * phraseIntensityLevel + beatGlobalEnv, 0.0f, 0.65f);
                const float targetP = std::clamp(0.05f * phraseIntensityLevel + beatPerGaussEnv, 0.0f, 0.68f);

                // Ultra-fast attack (~20ms) on hits, smooth tempo-locked release
                const float aG = (safeDt > 0.0f) ? (1.0f - std::exp(-safeDt / ((targetG > morphGlobalWeight) ? 0.020f : 0.060f))) : 1.0f;
                const float aP = (safeDt > 0.0f) ? (1.0f - std::exp(-safeDt / ((targetP > morphPerGaussWeight) ? 0.020f : 0.055f))) : 1.0f;

                morphGlobalWeight += (targetG - morphGlobalWeight) * aG;
                morphPerGaussWeight += (targetP - morphPerGaussWeight) * aP;

                // Cap combined effect weight to <= 0.88 (so at least ~12% Normal anchor remains on peak hits,
                // and ~80-95% Normal between beats!)
                const float combined = morphGlobalWeight + morphPerGaussWeight;
                if (combined > 0.88f)
                {
                    const float s = 0.88f / combined;
                    morphGlobalWeight *= s;
                    morphPerGaussWeight *= s;
                }

                // Escalate effective Global + Per-Gaussian intensity per transient hit!
                effectiveAudioIntensity = std::clamp(
                    audioIntensity * (0.65f + 0.75f * phraseIntensityLevel + 0.80f * beatIntensityBoost),
                    0.15f, 6.0f);

                params.intensity = effectiveAudioIntensity;
                params.globalWeight = morphGlobalWeight;
                params.perGaussWeight = morphPerGaussWeight;
                params.complementWeight =
                    (modeEnum == SplatRenderer::AudioModulationMode::TransientMorphComplement) ? 1.0f : 0.0f;
            }

            prevAudioTransient = m.aboveGate ? m.transient : 0.0f;
        }
    }

    splatRenderer->SetAudioModulation(params);
}

void App::ProcessEvent(const SDL_Event& event)
{
#ifdef USE_SDL
    inputBuddy->ProcessEvent(event);
#endif
}

void App::UpdateFps(float fps)
{
    lastFps = fps;
    if (!opt.drawFps)
    {
        return;
    }
    std::string text = "fps: " + std::to_string((int)fps);
    if (fpsText != 0)
    {
        textRenderer->RemoveText(fpsText);
    }
    fpsText = textRenderer->AddScreenTextWithDropShadow(glm::ivec2(0, 0), TEXT_NUM_ROWS, WHITE, BLACK, text);

//#define FIND_BEST_NUM_BLOCKS_PER_WORKGROUP
#ifdef FIND_BEST_NUM_BLOCKS_PER_WORKGROUP
    Log::E("%s\n", text.c_str());
    fpsVec.push_back(fps);
    const uint32_t STEP_SIZE = 64;
    if (fpsVec.size() == 2)
    {
        float dFps = fpsVec[1] - fpsVec[0];

        uint32_t x = splatRenderer->numBlocksPerWorkgroup - STEP_SIZE;
        Log::E("    (%.3f -> %.3f) dFps = %.3f, x = %u\n", fpsVec[0], fpsVec[1], dFps, x);
        if (dFps < 0)
        {
            Log::E("    FPS DOWN, new x = %u\n", x - STEP_SIZE);
            if (splatRenderer->numBlocksPerWorkgroup > STEP_SIZE)
            {
                splatRenderer->numBlocksPerWorkgroup = x - STEP_SIZE;
            }
        }
        else
        {
            Log::E("    FPS UP, new x = %u\n", x + STEP_SIZE);
            splatRenderer->numBlocksPerWorkgroup = x + STEP_SIZE;
        }

        fpsVec.clear();
    }
    else
    {
        splatRenderer->numBlocksPerWorkgroup = splatRenderer->numBlocksPerWorkgroup + STEP_SIZE;
    }
#endif
}

bool App::Process(float dt)
{
    if (opt.vrMode)
    {
        if (!xrBuddy->PollEvents())
        {
            Log::E("xrBuddy PollEvents failed\n");
            return false;
        }

        if (!xrBuddy->SyncInput())
        {
            Log::E("xrBuddy SyncInput failed\n");
            return false;
        }

        // copy vr input into MagicCarpet
        MagicCarpet::Pose headPose, rightPose, leftPose;
        if (!xrBuddy->GetActionPosition("head_pose", &headPose.pos, &headPose.posValid, &headPose.posTracked))
        {
            Log::W("xrBuddy GetActionPosition(head_pose) failed\n");
        }
        if (!xrBuddy->GetActionOrientation("head_pose", &headPose.rot, &headPose.rotValid, &headPose.rotTracked))
        {
            Log::W("xrBuddy GetActionOrientation(head_pose) failed\n");
        }
        xrBuddy->GetActionPosition("l_aim_pose", &leftPose.pos, &leftPose.posValid, &leftPose.posTracked);
        xrBuddy->GetActionOrientation("l_aim_pose", &leftPose.rot, &leftPose.rotValid, &leftPose.rotTracked);
        xrBuddy->GetActionPosition("r_aim_pose", &rightPose.pos, &rightPose.posValid, &rightPose.posTracked);
        xrBuddy->GetActionOrientation("r_aim_pose", &rightPose.rot, &rightPose.rotValid, &rightPose.rotTracked);

        glm::vec2 leftStick(0.0f, 0.0f);
        glm::vec2 rightStick(0.0f, 0.0f);
        bool valid = false;
        bool changed = false;
        xrBuddy->GetActionVec2("l_stick", &leftStick, &valid, &changed);
        xrBuddy->GetActionVec2("r_stick", &rightStick, &valid, &changed);

        // Convert trackpad into a "stick", for HTC Vive controllers
        glm::vec2 leftTrackpadStick(0.0f, 0.0f);
        bool leftTrackpadClick = false;
        xrBuddy->GetActionBool("l_trackpad_click", &leftTrackpadClick, &valid, &changed);
        if (leftTrackpadClick && valid)
        {
            xrBuddy->GetActionFloat("l_trackpad_x", &leftTrackpadStick.x, &valid, &changed);
            xrBuddy->GetActionFloat("l_trackpad_y", &leftTrackpadStick.y, &valid, &changed);
        }
        else
        {
            leftTrackpadStick = glm::vec2(0.0f, 0.0f);
        }

        glm::vec2 rightTrackpadStick(0.0f, 0.0f);
        bool rightTrackpadClick = false;
        xrBuddy->GetActionBool("r_trackpad_click", &rightTrackpadClick, &valid, &changed);
        if (rightTrackpadClick && valid)
        {
            xrBuddy->GetActionFloat("r_trackpad_x", &rightTrackpadStick.x, &valid, &changed);
            xrBuddy->GetActionFloat("r_trackpad_y", &rightTrackpadStick.y, &valid, &changed);
        }
        else
        {
            rightTrackpadStick = glm::vec2(0.0f, 0.0f);
        }

        MagicCarpet::ButtonState buttonState;
        xrBuddy->GetActionBool("l_select_click", &buttonState.leftTrigger, &valid, &changed);
        xrBuddy->GetActionBool("r_select_click", &buttonState.rightTrigger, &valid, &changed);
        xrBuddy->GetActionBool("l_squeeze_click", &buttonState.leftGrip, &valid, &changed);
        xrBuddy->GetActionBool("r_squeeze_click", &buttonState.rightGrip, &valid, &changed);
        magicCarpet->Process(headPose, leftPose, rightPose, leftStick + leftTrackpadStick,
                             rightStick + rightTrackpadStick, buttonState, dt);
    }
#ifdef USE_SDL

    const float safeDt = std::clamp(dt, 0.001f, 0.1f);
    if (cameraTour && cameraTour->IsPlaying())
    {
        InputBuddy::Joypad joypad = inputBuddy->GetJoypad();
        float roll = 0.0f;
        roll -= joypad.lb ? 1.0f : 0.0f;
        roll += joypad.rb ? 1.0f : 0.0f;
        const glm::vec2 stickLook = glm::clamp(joypad.rightStick + virtualRightStick, -1.0f, 1.0f);
        const float rollInput = glm::clamp(roll + virtualRoll, -1.0f, 1.0f);

        const float yawDeltaRad = ROT_SPEED * (-stickLook.x * safeDt - mouseLookStick.x);
        const float pitchDeltaRad = ROT_SPEED * (stickLook.y * safeDt + mouseLookStick.y);
        const float rollDeltaRad = ROT_SPEED * (rollInput * safeDt);
        const bool lookInputActive = mouseLook ||
                                     (glm::length(stickLook) > 0.01f) ||
                                     (glm::length(mouseLookStick) > 0.0001f) ||
                                     (std::fabs(rollInput) > 0.05f);

        cameraTour->UpdateLookAround(safeDt, yawDeltaRad, pitchDeltaRad, rollDeltaRad, lookInputActive);

        AudioMetrics am{};
        const bool audioActive = (audioAnalyzer && audioAnalyzer->IsCapturing());
        if (audioActive)
        {
            am = audioAnalyzer->GetMetrics();
        }
        glm::mat4 tourCamMat(1.0f);
        if (cameraTour->Update(safeDt, am, audioActive, tourCamMat))
        {
            flyCam->SetCameraMat(tourCamMat);
        }
        mouseLookStick = glm::vec2(0.0f, 0.0f);
    }
    else
    {
        InputBuddy::Joypad joypad = inputBuddy->GetJoypad();
        float roll = 0.0f;
        roll -= joypad.lb ? 1.0f : 0.0f;
        roll += joypad.rb ? 1.0f : 0.0f;
        flyCam->Process(glm::clamp(joypad.leftStick + virtualLeftStick, -1.0f, 1.0f),
                        glm::clamp(joypad.rightStick + virtualRightStick, -1.0f, 1.0f) + mouseLookStick / safeDt,
                        glm::clamp(roll + virtualRoll, -1.0f, 1.0f), glm::clamp(virtualUp, -1.0f, 1.0f), safeDt);
        mouseLookStick = glm::vec2(0.0f, 0.0f);
    }

#endif
    return true;
}

bool App::Render(float dt, const glm::ivec2& windowSize)
{
    int width = windowSize.x;
    int height = windowSize.y;

    if (opt.vrMode)
    {
        if (xrBuddy->SessionReady())
        {
            if (!xrBuddy->RenderFrame())
            {
                Log::E("xrBuddy RenderFrame failed\n");
                return false;
            }
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
#ifndef __ANDROID__
        // render desktop.
        Clear(windowSize, true);
        RenderDesktop(windowSize, desktopProgram, xrBuddy->GetColorTexture(), true);

        if (opt.drawFps)
        {
            glm::vec4 viewport(0.0f, 0.0f, (float)width, (float)height);
            glm::vec2 nearFar(Z_NEAR, Z_FAR);
            glm::mat4 projMat = glm::perspective(FOVY, (float)width / (float)height, Z_NEAR, Z_FAR);
            textRenderer->Render(glm::mat4(1.0f), projMat, viewport, nearFar);
        }
#endif
    }
    else
    {
        // lazy init of fbo, fbo is only used for HalfFloat, Float option.
        if (opt.frameBuffer != Options::FrameBuffer::Default && fboSize != windowSize)
        {
            fbo = std::make_shared<FrameBuffer>();

            Texture::Params texParams;
            texParams.minFilter = FilterType::Nearest;
            texParams.magFilter = FilterType::Nearest;
            texParams.sWrap = WrapType::ClampToEdge;
            texParams.tWrap = WrapType::ClampToEdge;
            if (opt.frameBuffer == Options::FrameBuffer::HalfFloat)
            {
                fboColorTex = std::make_shared<Texture>(windowSize.x, windowSize.y,
                                                        GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT,
                                                        texParams);
            }
            else if (opt.frameBuffer == Options::FrameBuffer::Float)
            {
                fboColorTex = std::make_shared<Texture>(windowSize.x, windowSize.y,
                                                        GL_RGBA32F, GL_RGBA, GL_FLOAT,
                                                        texParams);
            }
            else
            {
                Log::E("BAD opt.frameBuffer type!\n");
            }

            fbo->AttachColor(fboColorTex);

            fboSize = windowSize;
        }

        if (opt.frameBuffer != Options::FrameBuffer::Default && fbo)
        {
            fbo->Bind();
        }

        Clear(windowSize, true);

        glm::mat4 cameraMat = flyCam->GetCameraMat();
        glm::vec4 viewport(0.0f, 0.0f, (float)width, (float)height);
        glm::vec2 nearFar(Z_NEAR, Z_FAR);
        glm::mat4 projMat = glm::perspective(FOVY, (float)width / (float)height, Z_NEAR, Z_FAR);

        if (opt.drawDebug)
        {
            DrawXtionFrustumGizmo();
            DrawCameraTourGizmo();
            debugRenderer->Render(cameraMat, projMat, viewport, nearFar);
        }

        if (cameraPathRenderer)
        {
            cameraPathRenderer->SetShowCameras(opt.drawCameraFrustums);
            cameraPathRenderer->SetShowPath(opt.drawCameraPath);
            cameraPathRenderer->Render(cameraMat, projMat, viewport, nearFar);
        }

        if (opt.drawCarpet)
        {
            magicCarpet->Render(cameraMat, projMat, viewport, nearFar);
        }

        if (opt.drawPointCloud && pointRenderer)
        {
            pointRenderer->Render(cameraMat, projMat, viewport, nearFar);
        }
        else
        {
            UpdateAudioModulation(dt);
            splatRenderer->Sort(cameraMat, projMat, viewport, nearFar);
            splatRenderer->Render(cameraMat, projMat, viewport, nearFar);
        }

        if (depthOverlayRenderer)
        {
            if (xtionCamera)
            {
                depthOverlayRenderer->UpdateFromCamera(*xtionCamera);
            }
            depthOverlayRenderer->Render(cameraMat, projMat, viewport, true);
        }

        if (poseRenderer)
        {
            UpdateDepthPoseDetection();
            poseRenderer->Render(cameraMat, projMat);
        }

        if (opt.drawFps || opt.drawXtionHud)
        {
            if (opt.drawXtionHud && (frameNum % 6 == 0))
            {
                UpdateXtionHudText();
            }
            textRenderer->Render(cameraMat, projMat, viewport, nearFar);
        }

        if (opt.frameBuffer != Options::FrameBuffer::Default && fbo)
        {
            // render fbo colorTexture as a full screen quad to the default fbo
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            Clear(windowSize, true);
            RenderDesktop(windowSize, desktopProgram, fbo->GetColorTexture()->texture, false);
        }
    }

    debugRenderer->EndFrame();

    frameNum++;

    return true;
}

void App::OnQuit(const VoidCallback& cb)
{
    quitCallback = cb;
}

void App::OnResize(const ResizeCallback& cb)
{
    resizeCallback = cb;
}
