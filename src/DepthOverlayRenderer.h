#pragma once

#include <cstdint>
#include <glm/glm.hpp>
#include <memory>

#include "XtionCamera.h"

class Program;

enum class DepthOverlayMode
{
    Off = 0,
    PointCloud3D = 1,
    Hud2D = 2,
    Both = 3
};

class DepthOverlayRenderer
{
public:
    DepthOverlayRenderer();
    ~DepthOverlayRenderer();

    DepthOverlayRenderer(const DepthOverlayRenderer&) = delete;
    DepthOverlayRenderer& operator=(const DepthOverlayRenderer&) = delete;

    bool Init();
    void Shutdown();

    // Pulls the latest depth frame and intrinsics from XtionCamera if newer.
    void UpdateFromCamera(const XtionCamera& camera);

    // Direct upload entry point for 16-bit millimeter depth buffers.
    void UpdateDepthFrame(const uint16_t* depthMm, int width, int height, uint64_t frameId);
    void ClearFrame();

    void SetIntrinsics(const XtionCamera::DepthIntrinsics& intrinsicsIn) { intrinsics = intrinsicsIn; }
    const XtionCamera::DepthIntrinsics& GetIntrinsics() const { return intrinsics; }

    // Configures T_splat_from_cam applied to back-projected 3D depth points.
    void SetModelTransform(const glm::mat4& modelTransformIn) { modelTransform = modelTransformIn; }
    const glm::mat4& GetModelTransform() const { return modelTransform; }

    void SetMode(DepthOverlayMode modeIn);
    DepthOverlayMode GetMode() const { return mode; }
    DepthOverlayMode CycleMode();
    void SetPointCloudVisible(bool visible);
    bool IsPointCloudVisible() const;
    bool TogglePointCloud();
    void SetHud2DVisible(bool visible);
    bool IsHud2DVisible() const;
    bool ToggleHud2D();
    // Hides all depth visuals (3D point cloud + 2D depth image) or restores the previous mode
    // while keeping the underlying Xtion depth stream running for pose detection.
    bool ToggleAllDepthVisuals();
    static const char* GetModeName(DepthOverlayMode m);
    bool HasValidFrame() const { return hasValidFrame; }

    void SetDepthRangeMeters(float minDepthM, float maxDepthM) { depthRangeM = glm::vec2(minDepthM, maxDepthM); }
    void SetPointSize(float sizePx) { pointSize = sizePx; }
    // rgb = tint color, a = blend weight [0 = pure depth colormap, 1 = solid tint]
    void SetPointTint(const glm::vec4& tint) { pointTint = tint; }
    void SetPointAlpha(float alpha) { pointAlpha = alpha; }
    void SetHudAlpha(float alpha) { hudAlpha = alpha; }
    void SetHudFullscreen(bool fullscreen) { hudFullscreen = fullscreen; }
    bool IsHudFullscreen() const { return hudFullscreen; }
    bool ToggleHudFullscreen() { hudFullscreen = !hudFullscreen; return hudFullscreen; }

    // Renders active overlay modes (3D point cloud and/or 2D HUD).
    // cameraMat is camera-to-world (view = inverse(cameraMat)), matching SplatRenderer.
    void Render(const glm::mat4& cameraMat, const glm::mat4& projMat,
                const glm::vec4& viewport, bool allowHud2D = true);

    void Render3DPointCloud(const glm::mat4& cameraMat, const glm::mat4& projMat);
    void Render2DHud(const glm::vec4& viewport);

private:
    std::shared_ptr<Program> pointsProg;
    std::shared_ptr<Program> hudProg;

    uint32_t emptyVao = 0;
    uint32_t depthTex = 0;
    int texWidth = 0;
    int texHeight = 0;
    uint64_t lastUploadedFrameId = 0;
    bool hasValidFrame = false;

    XtionCamera::DepthFrame stagingFrame;
    XtionCamera::DepthIntrinsics intrinsics;

    // Default T_splat_from_cam rotates 180 deg around X to align OpenNI (+Y down, +Z forward)
    // with OpenGL/Splatapult (+Y up, -Z forward).
    glm::mat4 modelTransform;

    DepthOverlayMode mode = DepthOverlayMode::Off;
    DepthOverlayMode lastNonOffMode = DepthOverlayMode::Both;
    glm::vec2 depthRangeM = glm::vec2(0.4f, 4.5f);
    float pointSize = 3.0f;
    glm::vec4 pointTint = glm::vec4(0.15f, 0.95f, 1.0f, 0.15f);
    float pointAlpha = 0.9f;
    float hudAlpha = 0.85f;
    bool hudFullscreen = false;
};
