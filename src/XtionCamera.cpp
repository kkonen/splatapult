#include "XtionCamera.h"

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

void XtionCamera::Shutdown()
{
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
    uint64_t nextFrameId = 0;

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

        ++nextFrameId;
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
