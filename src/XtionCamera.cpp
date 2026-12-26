#include "XtionCamera.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>

#include "core/log.h"

#ifdef HAVE_OPENNI2
#include <OpenNI.h>
#endif

struct XtionCamera::Impl
{
#ifdef HAVE_OPENNI2
    bool openniInitialized = false;
    bool deviceOpened = false;
    bool streamCreated = false;
    bool streamStarted = false;
    openni::Device device;
    openni::VideoStream depthStream;
#endif
};

XtionCamera::XtionCamera()
    : impl(std::make_unique<Impl>())
{
}

XtionCamera::~XtionCamera()
{
    Shutdown();
}

bool XtionCamera::Init(int desiredWidth, int desiredHeight, int desiredFps)
{
    Shutdown();

#ifndef HAVE_OPENNI2
    (void)desiredWidth;
    (void)desiredHeight;
    (void)desiredFps;
    Log::W("XtionCamera: built without OpenNI2 support; running without live depth camera.\n");
    return false;
#else
    try
    {
        openni::Status rc = openni::OpenNI::initialize();
        if (rc != openni::STATUS_OK)
        {
            Log::W("XtionCamera: OpenNI::initialize failed (%s). Running without live depth camera.\n",
                   openni::OpenNI::getExtendedError());
            return false;
        }
        impl->openniInitialized = true;

        openni::Array<openni::DeviceInfo> deviceList;
        openni::OpenNI::enumerateDevices(&deviceList);
        if (deviceList.getSize() == 0)
        {
            Log::W("XtionCamera: No OpenNI2 device connected. Running in .ply-only mode without live depth camera.\n");
            Shutdown();
            return false;
        }

        rc = impl->device.open(openni::ANY_DEVICE);
        if (rc != openni::STATUS_OK)
        {
            Log::W("XtionCamera: Failed to open OpenNI2 device (%s). Running without live depth camera.\n",
                   openni::OpenNI::getExtendedError());
            Shutdown();
            return false;
        }
        impl->deviceOpened = true;

        if (!impl->device.hasSensor(openni::SENSOR_DEPTH))
        {
            Log::W("XtionCamera: Connected OpenNI2 device has no depth sensor. Running without live depth camera.\n");
            Shutdown();
            return false;
        }

        rc = impl->depthStream.create(impl->device, openni::SENSOR_DEPTH);
        if (rc != openni::STATUS_OK)
        {
            Log::W("XtionCamera: Failed to create depth stream (%s). Running without live depth camera.\n",
                   openni::OpenNI::getExtendedError());
            Shutdown();
            return false;
        }
        impl->streamCreated = true;

        // Select a 640x480 (or desired) 1mm depth video mode if supported
        const openni::SensorInfo& sensorInfo = impl->depthStream.getSensorInfo();
        const openni::Array<openni::VideoMode>& modes = sensorInfo.getSupportedVideoModes();
        bool modeSelected = false;
        openni::VideoMode chosenMode;

        for (int i = 0; i < modes.getSize(); ++i)
        {
            const openni::VideoMode& m = modes[i];
            bool isDepth = (m.getPixelFormat() == openni::PIXEL_FORMAT_DEPTH_1_MM ||
                            m.getPixelFormat() == openni::PIXEL_FORMAT_DEPTH_100_UM);
            if (!isDepth)
            {
                continue;
            }

            if (m.getResolutionX() == desiredWidth && m.getResolutionY() == desiredHeight)
            {
                if (!modeSelected)
                {
                    chosenMode = m;
                    modeSelected = true;
                }
                else
                {
                    bool betterFormat = (m.getPixelFormat() == openni::PIXEL_FORMAT_DEPTH_1_MM &&
                                         chosenMode.getPixelFormat() != openni::PIXEL_FORMAT_DEPTH_1_MM);
                    bool sameFormat = (m.getPixelFormat() == chosenMode.getPixelFormat());
                    bool betterFps = (m.getFps() == desiredFps && chosenMode.getFps() != desiredFps);
                    if (betterFormat || (sameFormat && betterFps))
                    {
                        chosenMode = m;
                    }
                }
            }
        }

        if (modeSelected)
        {
            impl->depthStream.setVideoMode(chosenMode);
        }
        else
        {
            openni::VideoMode fallbackMode;
            fallbackMode.setResolution(desiredWidth, desiredHeight);
            fallbackMode.setFps(desiredFps);
            fallbackMode.setPixelFormat(openni::PIXEL_FORMAT_DEPTH_1_MM);
            impl->depthStream.setVideoMode(fallbackMode);
        }

        // Disable mirroring so pixel coordinates follow standard right-handed pinhole geometry
        if (impl->depthStream.isPropertySupported(openni::STREAM_PROPERTY_MIRRORING))
        {
            impl->depthStream.setMirroringEnabled(false);
        }

        rc = impl->depthStream.start();
        if (rc != openni::STATUS_OK)
        {
            Log::W("XtionCamera: Failed to start depth stream (%s). Running without live depth camera.\n",
                   openni::OpenNI::getExtendedError());
            Shutdown();
            return false;
        }
        impl->streamStarted = true;

        // Query actual mode & FOV to populate intrinsics (falling back to Xtion Pro defaults)
        openni::VideoMode activeMode = impl->depthStream.getVideoMode();
        int w = activeMode.getResolutionX() > 0 ? activeMode.getResolutionX() : desiredWidth;
        int h = activeMode.getResolutionY() > 0 ? activeMode.getResolutionY() : desiredHeight;
        float hfov = impl->depthStream.getHorizontalFieldOfView();
        float vfov = impl->depthStream.getVerticalFieldOfView();

        DepthIntrinsics computed;
        computed.cx = static_cast<float>(w) * 0.5f;
        computed.cy = static_cast<float>(h) * 0.5f;

        if (hfov > 0.01f && hfov < 3.13f)
        {
            computed.fx = (static_cast<float>(w) * 0.5f) / std::tan(hfov * 0.5f);
        }
        else
        {
            computed.fx = 570.3422f * (static_cast<float>(w) / 640.0f);
        }

        if (vfov > 0.01f && vfov < 3.13f)
        {
            computed.fy = (static_cast<float>(h) * 0.5f) / std::tan(vfov * 0.5f);
        }
        else
        {
            computed.fy = 570.3422f * (static_cast<float>(h) / 480.0f);
        }

        {
            std::lock_guard<std::mutex> lock(frameMutex);
            intrinsics = computed;
        }

        const openni::DeviceInfo& devInfo = impl->device.getDeviceInfo();
        Log::I("XtionCamera: Opened %s %s (%dx%d @ %dfps), intrinsics fx=%.2f fy=%.2f cx=%.1f cy=%.1f\n",
               devInfo.getVendor(), devInfo.getName(), w, h, activeMode.getFps(),
               computed.fx, computed.fy, computed.cx, computed.cy);

        connected.store(true, std::memory_order_release);
        running.store(true, std::memory_order_release);
        captureThread = std::thread(&XtionCamera::CaptureLoop, this);
        return true;
    }
    catch (const std::exception& e)
    {
        Log::W("XtionCamera: Exception during initialization (%s). Running without live depth camera.\n", e.what());
        Shutdown();
        return false;
    }
    catch (...)
    {
        Log::W("XtionCamera: Unknown exception during initialization. Running without live depth camera.\n");
        Shutdown();
        return false;
    }
#endif
}

void XtionCamera::StopMockupThread()
{
    mockupRunning.store(false, std::memory_order_release);
    if (mockupThread.joinable())
    {
        mockupThread.join();
    }
    mockupActive.store(false, std::memory_order_release);
}

void XtionCamera::SetMockupEnabled(bool enabled)
{
    if (enabled)
    {
        if (mockupActive.load(std::memory_order_acquire))
        {
            return;
        }
        StopMockupThread();
        // Reset intrinsics to typical 640x480 Xtion Pro depth intrinsics if no hardware set them
        if (!connected.load(std::memory_order_acquire))
        {
            std::lock_guard<std::mutex> lock(frameMutex);
            intrinsics = DepthIntrinsics{};
        }
        mockupActive.store(true, std::memory_order_release);
        mockupRunning.store(true, std::memory_order_release);
        mockupThread = std::thread(&XtionCamera::MockupLoop, this);
        Log::I("XtionCamera: Mockup depth stream ENABLED (640x480 @ 30fps)\n");
    }
    else
    {
        if (!mockupActive.load(std::memory_order_acquire) && !mockupThread.joinable())
        {
            return;
        }
        StopMockupThread();
        if (!connected.load(std::memory_order_acquire))
        {
            std::lock_guard<std::mutex> lock(frameMutex);
            latestFrame = DepthFrame{};
        }
        Log::I("XtionCamera: Mockup depth stream DISABLED\n");
    }
}

bool XtionCamera::ToggleMockup()
{
    const bool next = !IsMockupActive();
    SetMockupEnabled(next);
    return next;
}

void XtionCamera::Shutdown()
{
    StopMockupThread();
    running.store(false, std::memory_order_release);
    if (captureThread.joinable())
    {
        captureThread.join();
    }
    connected.store(false, std::memory_order_release);

#ifdef HAVE_OPENNI2
    if (impl)
    {
        if (impl->streamStarted && impl->depthStream.isValid())
        {
            impl->depthStream.stop();
        }
        impl->streamStarted = false;

        if (impl->streamCreated && impl->depthStream.isValid())
        {
            impl->depthStream.destroy();
        }
        impl->streamCreated = false;

        if (impl->deviceOpened && impl->device.isValid())
        {
            impl->device.close();
        }
        impl->deviceOpened = false;

        if (impl->openniInitialized)
        {
            openni::OpenNI::shutdown();
            impl->openniInitialized = false;
        }
    }
#endif
}

void XtionCamera::CaptureLoop()
{
#ifdef HAVE_OPENNI2
    openni::VideoStream* streams[] = { &impl->depthStream };
    openni::VideoFrameRef frameRef;
    std::vector<uint16_t> stagingBuffer;

    while (running.load(std::memory_order_acquire))
    {
        int readyIndex = -1;
        openni::Status rc = openni::OpenNI::waitForAnyStream(streams, 1, &readyIndex, 100);
        if (rc == openni::STATUS_TIME_OUT)
        {
            continue;
        }
        if (rc != openni::STATUS_OK || readyIndex != 0)
        {
            continue;
        }

        rc = impl->depthStream.readFrame(&frameRef);
        if (rc != openni::STATUS_OK || !frameRef.isValid() || frameRef.getData() == nullptr)
        {
            continue;
        }

        const int width = frameRef.getWidth();
        const int height = frameRef.getHeight();
        const int strideBytes = frameRef.getStrideInBytes();
        if (width <= 0 || height <= 0)
        {
            frameRef.release();
            continue;
        }

        const size_t pixelCount = static_cast<size_t>(width) * static_cast<size_t>(height);
        stagingBuffer.resize(pixelCount);

        const openni::PixelFormat fmt = frameRef.getVideoMode().getPixelFormat();
        const uint8_t* srcBytes = static_cast<const uint8_t*>(frameRef.getData());

        if (fmt == openni::PIXEL_FORMAT_DEPTH_100_UM)
        {
            for (int y = 0; y < height; ++y)
            {
                const uint16_t* srcRow = reinterpret_cast<const uint16_t*>(srcBytes + static_cast<size_t>(y) * strideBytes);
                uint16_t* dstRow = stagingBuffer.data() + static_cast<size_t>(y) * width;
                for (int x = 0; x < width; ++x)
                {
                    dstRow[x] = static_cast<uint16_t>(srcRow[x] / 10u);
                }
            }
        }
        else if (strideBytes == width * static_cast<int>(sizeof(uint16_t)))
        {
            std::memcpy(stagingBuffer.data(), srcBytes, pixelCount * sizeof(uint16_t));
        }
        else
        {
            for (int y = 0; y < height; ++y)
            {
                const uint8_t* srcRow = srcBytes + static_cast<size_t>(y) * strideBytes;
                uint16_t* dstRow = stagingBuffer.data() + static_cast<size_t>(y) * width;
                std::memcpy(dstRow, srcRow, static_cast<size_t>(width) * sizeof(uint16_t));
            }
        }

        const uint64_t timestampUs = frameRef.getTimestamp();
        frameRef.release();

        const uint64_t nextFrameId = frameCounter.fetch_add(1, std::memory_order_relaxed) + 1;
        if (!mockupActive.load(std::memory_order_acquire))
        {
            std::lock_guard<std::mutex> lock(frameMutex);
            latestFrame.data.swap(stagingBuffer);
            latestFrame.width = width;
            latestFrame.height = height;
            latestFrame.frameId = nextFrameId;
            latestFrame.timestampUs = timestampUs;
        }
    }
#endif
}

void XtionCamera::MockupLoop()
{
    constexpr int W = 640;
    constexpr int H = 480;
    const DepthIntrinsics intr = getIntrinsics();
    const float invFx = 1.0f / std::max(intr.fx, 1.0f);
    const float invFy = 1.0f / std::max(intr.fy, 1.0f);

    std::vector<uint16_t> buf(static_cast<size_t>(W) * static_cast<size_t>(H), 0);
    auto tStart = std::chrono::steady_clock::now();

    // Helper: ray-sphere intersection along ray dir (dx, dy, 1.0), returns depth z in meters or large value
    auto hitSphere = [](float rx, float ry, float cx, float cy, float cz, float radius) -> float
    {
        // Ray P(z) = (rx*z, ry*z, z). Solve |P(z) - C|^2 = r^2
        const float a = rx * rx + ry * ry + 1.0f;
        const float b = -2.0f * (rx * cx + ry * cy + cz);
        const float c = cx * cx + cy * cy + cz * cz - radius * radius;
        const float disc = b * b - 4.0f * a * c;
        if (disc < 0.0f) return 1e6f;
        const float z = (-b - std::sqrt(disc)) / (2.0f * a);
        return (z > 0.35f) ? z : 1e6f;
    };

    // Helper: ray-capsule intersection in camera space (meters) for limbs/torso
    auto hitCapsule = [](float rx, float ry,
                         float ax, float ay, float az,
                         float bx, float by, float bz,
                         float radius) -> float
    {
        // Approximate capsule with 5 evenly spaced spheres along segment (fast & smooth at 640x480)
        float bestZ = 1e6f;
        for (int i = 0; i <= 4; ++i)
        {
            const float t = static_cast<float>(i) * 0.25f;
            const float cx = ax + (bx - ax) * t;
            const float cy = ay + (by - ay) * t;
            const float cz = az + (bz - az) * t;
            const float a = rx * rx + ry * ry + 1.0f;
            const float b = -2.0f * (rx * cx + ry * cy + cz);
            const float c = cx * cx + cy * cy + cz * cz - radius * radius;
            const float disc = b * b - 4.0f * a * c;
            if (disc >= 0.0f)
            {
                const float z = (-b - std::sqrt(disc)) / (2.0f * a);
                if (z > 0.35f && z < bestZ) bestZ = z;
            }
        }
        return bestZ;
    };

    while (mockupRunning.load(std::memory_order_acquire))
    {
        auto frameBegin = std::chrono::steady_clock::now();
        const float tSec = std::chrono::duration<float>(frameBegin - tStart).count();

        // Subtle realistic sway + waving right hand matching PoseRenderer's 1.75m test skeleton
        const float swayX = 0.06f * std::sin(tSec * 1.4f);
        const float waveDx = 0.09f * std::sin(tSec * 4.0f);
        const float waveDy = 0.04f * std::cos(tSec * 4.0f);

        // Floor plane at y = +0.86 m (camera +Y is down), back wall at z = 3.45 m
        constexpr float FLOOR_Y = 0.86f;
        constexpr float WALL_Z = 3.45f;

        for (int v = 0; v < H; ++v)
        {
            const float ry = (static_cast<float>(v) - intr.cy) * invFy;
            uint16_t* row = buf.data() + static_cast<size_t>(v) * W;

            for (int u = 0; u < W; ++u)
            {
                // Realistic 6-pixel invalid depth border (like real Xtion IR/depth disparity margin)
                if (u < 6 || u >= W - 6 || v < 4 || v >= H - 4)
                {
                    row[u] = 0;
                    continue;
                }

                const float rx = (static_cast<float>(u) - intr.cx) * invFx;

                // 1. Back wall + two side architectural calibration columns for easy alignment
                float zBest = WALL_Z;
                const float xAtWall = rx * WALL_Z;
                if (std::fabs(xAtWall) > 1.25f && std::fabs(xAtWall) < 1.65f)
                {
                    zBest = 2.85f; // protruding left/right calibration pillars
                }

                // 2. Floor plane (y = FLOOR_Y -> z = FLOOR_Y / ry when ry > 0)
                if (ry > 0.05f)
                {
                    const float zFloor = FLOOR_Y / ry;
                    if (zFloor > 0.55f && zFloor < zBest)
                    {
                        zBest = zFloor;
                    }
                }

                // 3. Calibration reference box on the left floor (x = -0.78m, z = 2.15m)
                {
                    const float zBox = hitSphere(rx, ry, -0.78f, 0.56f, 2.15f, 0.28f);
                    if (zBox < zBest) zBest = zBox;
                }

                // 4. Animated 3D humanoid at z = 1.75m (aligned with PoseRenderer's test skeleton!)
                // Bounding screen check to keep 30 FPS fast on any CPU
                if (rx > -0.45f && rx < 0.48f && ry > -0.60f && ry < 0.56f)
                {
                    const float zHead = hitSphere(rx, ry, swayX, -0.72f, 1.75f, 0.13f);
                    if (zHead < zBest) zBest = zHead;

                    const float zTorso = hitCapsule(rx, ry,
                                                    swayX, -0.52f, 1.75f,
                                                    swayX,  0.04f, 1.75f, 0.17f);
                    if (zTorso < zBest) zBest = zTorso;

                    // Left arm
                    const float zLArm = hitCapsule(rx, ry,
                                                   swayX - 0.20f, -0.48f, 1.75f,
                                                   swayX - 0.40f, -0.05f, 1.61f, 0.065f);
                    if (zLArm < zBest) zBest = zLArm;

                    // Right arm (upper + waving forearm)
                    const float zRUpper = hitCapsule(rx, ry,
                                                     swayX + 0.20f, -0.48f, 1.75f,
                                                     swayX + 0.33f, -0.31f, 1.68f, 0.065f);
                    if (zRUpper < zBest) zBest = zRUpper;

                    const float zRFore = hitCapsule(rx, ry,
                                                    swayX + 0.33f, -0.31f, 1.68f,
                                                    swayX + 0.43f + waveDx, -0.54f + waveDy, 1.58f, 0.06f);
                    if (zRFore < zBest) zBest = zRFore;

                    // Legs
                    const float zLLeg = hitCapsule(rx, ry,
                                                   swayX - 0.12f, 0.04f, 1.75f,
                                                   swayX - 0.15f, 0.84f, 1.78f, 0.08f);
                    if (zLLeg < zBest) zBest = zLLeg;

                    const float zRLeg = hitCapsule(rx, ry,
                                                   swayX + 0.12f, 0.04f, 1.75f,
                                                   swayX + 0.15f, 0.84f, 1.78f, 0.08f);
                    if (zRLeg < zBest) zBest = zRLeg;
                }

                const float mm = std::clamp(zBest * 1000.0f, 400.0f, 6000.0f);
                row[u] = static_cast<uint16_t>(mm);
            }
        }

        const uint64_t nextFrameId = frameCounter.fetch_add(1, std::memory_order_relaxed) + 1;
        const uint64_t timestampUs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(frameBegin - tStart).count());

        {
            std::lock_guard<std::mutex> lock(frameMutex);
            latestFrame.data = buf;
            latestFrame.width = W;
            latestFrame.height = H;
            latestFrame.frameId = nextFrameId;
            latestFrame.timestampUs = timestampUs;
        }

        // Pace to ~30 FPS (~33 ms)
        auto elapsed = std::chrono::steady_clock::now() - frameBegin;
        auto target = std::chrono::milliseconds(33);
        if (elapsed < target)
        {
            std::this_thread::sleep_for(target - elapsed);
        }
    }
}

bool XtionCamera::getLatestDepthFrame(DepthFrame& outFrame) const
{
    if (!isConnected())
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(frameMutex);
    if (latestFrame.frameId == 0 || latestFrame.data.empty())
    {
        return false;
    }
    outFrame = latestFrame;
    return true;
}

bool XtionCamera::getLatestDepthFrameIfNewer(uint64_t lastFrameId, DepthFrame& outFrame) const
{
    if (!isConnected())
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(frameMutex);
    if (latestFrame.frameId == 0 || latestFrame.frameId <= lastFrameId || latestFrame.data.empty())
    {
        return false;
    }
    outFrame = latestFrame;
    return true;
}

XtionCamera::DepthIntrinsics XtionCamera::getIntrinsics() const
{
    std::lock_guard<std::mutex> lock(frameMutex);
    return intrinsics;
}
