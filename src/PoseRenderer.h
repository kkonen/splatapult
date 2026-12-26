#pragma once

#include <cstdint>
#include <glm/glm.hpp>
#include <memory>
#include <vector>

class Program;

class PoseRenderer
{
public:
    struct Bone
    {
        uint32_t a;
        uint32_t b;
    };

    PoseRenderer();
    ~PoseRenderer();

    PoseRenderer(const PoseRenderer&) = delete;
    PoseRenderer& operator=(const PoseRenderer&) = delete;

    bool Init();
    void Shutdown();

    // Main pose input hook: pass 3D joint positions in camera space (millimeters)
    // and bone pairs (indices into jointsCamMm).
    // Plug live 3D joints from NiTE2 or an external pose detector here each frame.
    void SetSkeleton(const std::vector<glm::vec3>& jointsCamMm, const std::vector<Bone>& bonesIn);
    void ClearSkeleton();

    // Loads a hardcoded 15-joint NiTE2-style stick figure at ~1.75 m in front of the camera
    // for immediate visual alignment verification before attaching a live pose estimator.
    void LoadTestSkeleton();
    bool IsUsingTestSkeleton() const { return usingTestSkeleton; }

    // Shared T_splat_from_cam matrix (keep identical to DepthOverlayRenderer::SetModelTransform).
    void SetModelTransform(const glm::mat4& modelTransformIn) { modelTransform = modelTransformIn; }
    const glm::mat4& GetModelTransform() const { return modelTransform; }

    void SetEnabled(bool enabledIn) { enabled = enabledIn; }
    bool IsEnabled() const { return enabled; }
    bool ToggleEnabled() { enabled = !enabled; return enabled; }

    // Controls GL_DEPTH_TEST during skeleton rendering (true = occluded by splats, false = always visible).
    void SetDepthTestEnabled(bool enabledIn) { depthTestEnabled = enabledIn; }
    bool IsDepthTestEnabled() const { return depthTestEnabled; }
    bool ToggleDepthTest() { depthTestEnabled = !depthTestEnabled; return depthTestEnabled; }

    void SetBoneColor(const glm::vec4& color) { boneColor = color; }
    void SetJointColor(const glm::vec4& color) { jointColor = color; }
    void SetJointPointSize(float sizePx) { jointPointSize = sizePx; }
    void SetBoneLineWidth(float widthPx) { boneLineWidth = widthPx; }

    // Renders bones (GL_LINES) and joints (shaded spherical GL_POINTS) right after SplatRenderer.
    // cameraMat is camera-to-world (view = inverse(cameraMat)), matching SplatRenderer.
    void Render(const glm::mat4& cameraMat, const glm::mat4& projMat);

private:
    void UploadBuffersIfDirty();

    std::shared_ptr<Program> poseProg;
    uint32_t vao = 0;
    uint32_t jointVbo = 0;
    uint32_t boneEbo = 0;
    int posAttribLoc = -1;

    std::vector<glm::vec3> jointsMm;
    std::vector<uint32_t> boneIndices;
    bool buffersDirty = false;
    bool usingTestSkeleton = false;

    glm::mat4 modelTransform;
    bool enabled = false;
    bool depthTestEnabled = false;

    glm::vec4 boneColor = glm::vec4(1.0f, 0.35f, 0.12f, 1.0f);
    glm::vec4 jointColor = glm::vec4(1.0f, 0.92f, 0.18f, 1.0f);
    float jointPointSize = 14.0f;
    float boneLineWidth = 3.0f;
};
