#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

class XtionCamera
{
public:
    struct DepthIntrinsics
    {
        // Typical ASUS Xtion Pro Live 640x480 depth camera intrinsics
        float fx = 570.3422f;
        float fy = 570.3422f;
        float cx = 320.0f;
        float cy = 240.0f;
    };

    struct DepthFrame
    {
        std::vector<uint16_t> data; // 16-bit depth in millimeters (width * height)
        int width = 0;
        int height = 0;
        uint64_t frameId = 0;
        uint64_t timestampUs = 0;
    };

    XtionCamera();
    ~XtionCamera();

    XtionCamera(const XtionCamera&) = delete;
    XtionCamera& operator=(const XtionCamera&) = delete;

    // Initializes OpenNI2, opens default device, configures 640x480 depth stream,
    // and starts the background capture thread.
    // Returns false gracefully if no camera is connected or initialization fails.
    bool Init(int desiredWidth = 640, int desiredHeight = 480, int desiredFps = 30);

    // Stops capture thread, closes stream/device, and shuts down OpenNI2.
    void Shutdown();

    bool isConnected() const { return connected.load(std::memory_order_acquire) || mockupActive.load(std::memory_order_acquire); }
    bool IsConnected() const { return isConnected(); }
    bool IsHardwareConnected() const { return connected.load(std::memory_order_acquire); }

    // Mockup depth stream (30 FPS 640x480 synthetic 16-bit depth image with animated room + figure)
    // Allows testing 3D point cloud, 2D HUD, and splat alignment without physical hardware.
    void SetMockupEnabled(bool enabled);
    bool ToggleMockup();
    bool IsMockupActive() const { return mockupActive.load(std::memory_order_acquire); }

    // Non-blocking, thread-safe retrieval of the latest depth frame.
    // Returns true if a valid frame has been captured and copied into outFrame.
    bool getLatestDepthFrame(DepthFrame& outFrame) const;

    // Non-blocking, thread-safe retrieval that only copies if frameId > lastFrameId.
    // Returns true if a newer frame was copied into outFrame.
    bool getLatestDepthFrameIfNewer(uint64_t lastFrameId, DepthFrame& outFrame) const;

    DepthIntrinsics getIntrinsics() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;

    void CaptureLoop();
    void MockupLoop();
    void StopMockupThread();

    mutable std::mutex frameMutex;
    DepthFrame latestFrame;
    DepthIntrinsics intrinsics;

    std::atomic<bool> running{false};
    std::atomic<bool> connected{false};
    std::atomic<bool> mockupRunning{false};
    std::atomic<bool> mockupActive{false};
    std::atomic<uint64_t> frameCounter{0};
    std::thread captureThread;
    std::thread mockupThread;
};
