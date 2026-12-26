#include "DepthOverlayRenderer.h"

#ifdef __ANDROID__
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES3/gl3ext.h>
#else
#include <GL/glew.h>
#endif

#include <glm/gtc/matrix_transform.hpp>

#include "core/log.h"
#include "core/program.h"
#include "core/util.h"

DepthOverlayRenderer::DepthOverlayRenderer()
{
    // Rotate 180 deg around X so OpenNI camera space (+X right, +Y down, +Z forward)
    // aligns with Splatapult/OpenGL world space (+X right, +Y up, -Z forward).
    modelTransform = glm::rotate(glm::mat4(1.0f), glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f));
}

DepthOverlayRenderer::~DepthOverlayRenderer()
{
    Shutdown();
}

bool DepthOverlayRenderer::Init()
{
    GL_ERROR_CHECK("DepthOverlayRenderer::Init() begin");

    pointsProg = std::make_shared<Program>();
    if (!pointsProg->LoadVertFrag("shader/depth_points_vert.glsl", "shader/depth_points_frag.glsl"))
    {
        Log::E("DepthOverlayRenderer: failed to load depth point cloud shaders\n");
        return false;
    }

    hudProg = std::make_shared<Program>();
    if (!hudProg->LoadVertFrag("shader/depth_hud_vert.glsl", "shader/depth_hud_frag.glsl"))
    {
        Log::E("DepthOverlayRenderer: failed to load depth HUD shaders\n");
        return false;
    }

    glGenVertexArrays(1, &emptyVao);

    glGenTextures(1, &depthTex);
    glBindTexture(GL_TEXTURE_2D, depthTex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // Initialize a 1x1 zeroed R16UI texture so shaders always sample a valid texture object
    uint16_t zeroPixel = 0;
    GLint prevUnpackAlign = 4;
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &prevUnpackAlign);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 2);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R16UI, 1, 1, 0, GL_RED_INTEGER, GL_UNSIGNED_SHORT, &zeroPixel);
    glPixelStorei(GL_UNPACK_ALIGNMENT, prevUnpackAlign);
    glBindTexture(GL_TEXTURE_2D, 0);

    texWidth = 1;
    texHeight = 1;
    hasValidFrame = false;
    lastUploadedFrameId = 0;

    GL_ERROR_CHECK("DepthOverlayRenderer::Init() end");
    return true;
}

void DepthOverlayRenderer::Shutdown()
{
    if (depthTex != 0)
    {
        glDeleteTextures(1, &depthTex);
        depthTex = 0;
    }
    if (emptyVao != 0)
    {
        glDeleteVertexArrays(1, &emptyVao);
        emptyVao = 0;
    }
    pointsProg.reset();
    hudProg.reset();
    texWidth = 0;
    texHeight = 0;
    hasValidFrame = false;
    lastUploadedFrameId = 0;
}

void DepthOverlayRenderer::UpdateFromCamera(const XtionCamera& camera)
{
    if (!camera.isConnected())
    {
        return;
    }
    intrinsics = camera.getIntrinsics();
    if (camera.getLatestDepthFrameIfNewer(lastUploadedFrameId, stagingFrame))
    {
        UpdateDepthFrame(stagingFrame.data.data(), stagingFrame.width, stagingFrame.height, stagingFrame.frameId);
    }
}

void DepthOverlayRenderer::UpdateDepthFrame(const uint16_t* depthMm, int width, int height, uint64_t frameId)
{
    if (!depthMm || width <= 0 || height <= 0 || depthTex == 0)
    {
        return;
    }

    GLint prevUnpackAlign = 4;
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &prevUnpackAlign);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 2);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, depthTex);
    if (width != texWidth || height != texHeight)
    {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R16UI, width, height, 0,
                     GL_RED_INTEGER, GL_UNSIGNED_SHORT, depthMm);
        texWidth = width;
        texHeight = height;
    }
    else
    {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height,
                        GL_RED_INTEGER, GL_UNSIGNED_SHORT, depthMm);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    glPixelStorei(GL_UNPACK_ALIGNMENT, prevUnpackAlign);

    lastUploadedFrameId = frameId;
    hasValidFrame = true;
}

void DepthOverlayRenderer::ClearFrame()
{
    hasValidFrame = false;
    lastUploadedFrameId = 0;
}

void DepthOverlayRenderer::SetMode(DepthOverlayMode modeIn)
{
    if (modeIn != DepthOverlayMode::Off)
    {
        lastNonOffMode = modeIn;
    }
    mode = modeIn;
}

DepthOverlayMode DepthOverlayRenderer::CycleMode()
{
    int next = (static_cast<int>(mode) + 1) % 4;
    SetMode(static_cast<DepthOverlayMode>(next));
    return mode;
}

void DepthOverlayRenderer::SetPointCloudVisible(bool visible)
{
    const bool hudVisible = IsHud2DVisible();
    if (visible)
    {
        SetMode(hudVisible ? DepthOverlayMode::Both : DepthOverlayMode::PointCloud3D);
    }
    else
    {
        SetMode(hudVisible ? DepthOverlayMode::Hud2D : DepthOverlayMode::Off);
    }
}

bool DepthOverlayRenderer::IsPointCloudVisible() const
{
    return mode == DepthOverlayMode::PointCloud3D || mode == DepthOverlayMode::Both;
}

bool DepthOverlayRenderer::TogglePointCloud()
{
    const bool next = !IsPointCloudVisible();
    SetPointCloudVisible(next);
    return next;
}

void DepthOverlayRenderer::SetHud2DVisible(bool visible)
{
    const bool pcVisible = IsPointCloudVisible();
    if (visible)
    {
        SetMode(pcVisible ? DepthOverlayMode::Both : DepthOverlayMode::Hud2D);
    }
    else
    {
        SetMode(pcVisible ? DepthOverlayMode::PointCloud3D : DepthOverlayMode::Off);
    }
}

bool DepthOverlayRenderer::IsHud2DVisible() const
{
    return mode == DepthOverlayMode::Hud2D || mode == DepthOverlayMode::Both;
}

bool DepthOverlayRenderer::ToggleHud2D()
{
    const bool next = !IsHud2DVisible();
    SetHud2DVisible(next);
    return next;
}

bool DepthOverlayRenderer::ToggleAllDepthVisuals()
{
    if (mode != DepthOverlayMode::Off)
    {
        lastNonOffMode = mode;
        mode = DepthOverlayMode::Off;
        return false; // depth visuals now hidden
    }
    mode = lastNonOffMode;
    return true; // depth visuals restored
}

const char* DepthOverlayRenderer::GetModeName(DepthOverlayMode m)
{
    switch (m)
    {
    case DepthOverlayMode::Off:          return "Off";
    case DepthOverlayMode::PointCloud3D: return "3D Point Cloud";
    case DepthOverlayMode::Hud2D:        return "2D HUD Overlay";
    case DepthOverlayMode::Both:         return "Both (3D + 2D HUD)";
    }
    return "Unknown";
}

void DepthOverlayRenderer::Render(const glm::mat4& cameraMat, const glm::mat4& projMat,
                                  const glm::vec4& viewport, bool allowHud2D)
{
    if (mode == DepthOverlayMode::Off || !hasValidFrame)
    {
        return;
    }

    if (mode == DepthOverlayMode::PointCloud3D || mode == DepthOverlayMode::Both)
    {
        Render3DPointCloud(cameraMat, projMat);
    }

    if (allowHud2D && (mode == DepthOverlayMode::Hud2D || mode == DepthOverlayMode::Both))
    {
        Render2DHud(viewport);
    }
}

void DepthOverlayRenderer::Render3DPointCloud(const glm::mat4& cameraMat, const glm::mat4& projMat)
{
    if (!hasValidFrame || !pointsProg || depthTex == 0 || emptyVao == 0 || texWidth <= 0 || texHeight <= 0)
    {
        return;
    }

    GL_ERROR_CHECK("DepthOverlayRenderer::Render3DPointCloud() begin");

    const glm::mat4 viewMat = glm::inverse(cameraMat);
    const glm::mat4 mvpMat = projMat * viewMat * modelTransform;

    const GLboolean prevProgramPointSize = glIsEnabled(GL_PROGRAM_POINT_SIZE);
    const GLboolean prevBlend = glIsEnabled(GL_BLEND);
    const GLboolean prevDepthTest = glIsEnabled(GL_DEPTH_TEST);

    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

    pointsProg->Bind();
    pointsProg->SetUniform("mvpMat", mvpMat);
    pointsProg->SetUniform("intrinsics", glm::vec4(intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy));
    pointsProg->SetUniform("depthRangeM", depthRangeM);
    pointsProg->SetUniform("pointSize", pointSize);
    pointsProg->SetUniform("pointTint", pointTint);
    pointsProg->SetUniform("pointAlpha", pointAlpha);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, depthTex);
    pointsProg->SetUniform("depthTex", 0);

    glBindVertexArray(emptyVao);
    glDrawArrays(GL_POINTS, 0, texWidth * texHeight);
    glBindVertexArray(0);

    glBindTexture(GL_TEXTURE_2D, 0);

    if (!prevProgramPointSize) glDisable(GL_PROGRAM_POINT_SIZE);
    if (!prevBlend) glDisable(GL_BLEND);
    if (!prevDepthTest) glDisable(GL_DEPTH_TEST);

    GL_ERROR_CHECK("DepthOverlayRenderer::Render3DPointCloud() end");
}

void DepthOverlayRenderer::Render2DHud(const glm::vec4& viewport)
{
    if (!hasValidFrame || !hudProg || depthTex == 0 || emptyVao == 0 || texWidth <= 0 || texHeight <= 0)
    {
        return;
    }

    GL_ERROR_CHECK("DepthOverlayRenderer::Render2DHud() begin");

    const float vpW = viewport.z > 1.0f ? viewport.z : 1.0f;
    const float vpH = viewport.w > 1.0f ? viewport.w : 1.0f;

    glm::vec4 quadRectNdc(-1.0f, -1.0f, 1.0f, 1.0f);
    if (!hudFullscreen)
    {
        // Corner Picture-in-Picture (bottom-right) preserving depth aspect ratio (default 4:3)
        const float aspect = (texWidth > 1 && texHeight > 1)
                                 ? (static_cast<float>(texWidth) / static_cast<float>(texHeight))
                                 : (640.0f / 480.0f);
        const float marginPx = 16.0f;
        float pipW = vpW * 0.30f;
        float pipH = pipW / aspect;
        if (pipH > vpH * 0.40f)
        {
            pipH = vpH * 0.40f;
            pipW = pipH * aspect;
        }

        const float xMaxPx = vpW - marginPx;
        const float xMinPx = xMaxPx - pipW;
        const float yMinPx = marginPx;
        const float yMaxPx = yMinPx + pipH;

        quadRectNdc = glm::vec4(
            (xMinPx / vpW) * 2.0f - 1.0f,
            (yMinPx / vpH) * 2.0f - 1.0f,
            (xMaxPx / vpW) * 2.0f - 1.0f,
            (yMaxPx / vpH) * 2.0f - 1.0f);
    }

    const GLboolean prevDepthTest = glIsEnabled(GL_DEPTH_TEST);
    const GLboolean prevBlend = glIsEnabled(GL_BLEND);
    GLboolean prevDepthMask = GL_TRUE;
    glGetBooleanv(GL_DEPTH_WRITEMASK, &prevDepthMask);

    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

    hudProg->Bind();
    hudProg->SetUniform("quadRectNdc", quadRectNdc);
    hudProg->SetUniform("depthRangeM", depthRangeM);
    hudProg->SetUniform("hudAlpha", hudFullscreen ? (hudAlpha * 0.55f) : hudAlpha);
    hudProg->SetUniform("hasFrame", hasValidFrame ? 1 : 0);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, depthTex);
    hudProg->SetUniform("depthTex", 0);

    glBindVertexArray(emptyVao);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);

    glBindTexture(GL_TEXTURE_2D, 0);

    glDepthMask(prevDepthMask);
    if (prevDepthTest) glEnable(GL_DEPTH_TEST);
    if (!prevBlend) glDisable(GL_BLEND);

    GL_ERROR_CHECK("DepthOverlayRenderer::Render2DHud() end");
}
