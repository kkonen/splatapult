#include "PoseRenderer.h"

#ifdef __ANDROID__
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES3/gl3ext.h>
#else
#include <GL/glew.h>
#endif

#include <algorithm>
#include <glm/gtc/matrix_transform.hpp>

#include "core/log.h"
#include "core/program.h"
#include "core/util.h"

PoseRenderer::PoseRenderer()
{
    modelTransform = glm::rotate(glm::mat4(1.0f), glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f));
}

PoseRenderer::~PoseRenderer()
{
    Shutdown();
}

bool PoseRenderer::Init()
{
    GL_ERROR_CHECK("PoseRenderer::Init() begin");

    poseProg = std::make_shared<Program>();
    if (!poseProg->LoadVertFrag("shader/pose_vert.glsl", "shader/pose_frag.glsl"))
    {
        Log::E("PoseRenderer: failed to load pose shaders\n");
        return false;
    }

    posAttribLoc = poseProg->GetAttribLoc("positionMm");
    if (posAttribLoc < 0)
    {
        Log::E("PoseRenderer: failed to resolve positionMm attribute location\n");
        return false;
    }

    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &jointVbo);
    glGenBuffers(1, &boneEbo);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, jointVbo);
    glVertexAttribPointer(posAttribLoc, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), nullptr);
    glEnableVertexAttribArray(posAttribLoc);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, boneEbo);
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    LoadTestSkeleton();

    GL_ERROR_CHECK("PoseRenderer::Init() end");
    return true;
}

void PoseRenderer::Shutdown()
{
    if (boneEbo != 0)
    {
        glDeleteBuffers(1, &boneEbo);
        boneEbo = 0;
    }
    if (jointVbo != 0)
    {
        glDeleteBuffers(1, &jointVbo);
        jointVbo = 0;
    }
    if (vao != 0)
    {
        glDeleteVertexArrays(1, &vao);
        vao = 0;
    }
    poseProg.reset();
    jointsMm.clear();
    boneIndices.clear();
    buffersDirty = false;
}

void PoseRenderer::SetSkeleton(const std::vector<glm::vec3>& jointsCamMm, const std::vector<Bone>& bonesIn)
{
    jointsMm = jointsCamMm;
    boneIndices.clear();
    boneIndices.reserve(bonesIn.size() * 2);

    const uint32_t jointCount = static_cast<uint32_t>(jointsMm.size());
    for (const Bone& b : bonesIn)
    {
        if (b.a < jointCount && b.b < jointCount)
        {
            boneIndices.push_back(b.a);
            boneIndices.push_back(b.b);
        }
    }

    usingTestSkeleton = false;
    buffersDirty = true;
}

void PoseRenderer::ClearSkeleton()
{
    jointsMm.clear();
    boneIndices.clear();
    usingTestSkeleton = false;
    buffersDirty = true;
}

void PoseRenderer::LoadTestSkeleton()
{
    // 15-joint humanoid stick figure matching the NiTE2 joint layout,
    // placed at z = 1750 mm (1.75 m) in OpenNI camera space (+X right, +Y down, +Z forward).
    // Right hand is raised in a wave so left/right and up/down orientation is unmistakable.
    enum JointId : uint32_t
    {
        HEAD = 0,
        NECK = 1,
        LEFT_SHOULDER = 2,
        RIGHT_SHOULDER = 3,
        LEFT_ELBOW = 4,
        RIGHT_ELBOW = 5,
        LEFT_HAND = 6,
        RIGHT_HAND = 7,
        TORSO = 8,
        LEFT_HIP = 9,
        RIGHT_HIP = 10,
        LEFT_KNEE = 11,
        RIGHT_KNEE = 12,
        LEFT_FOOT = 13,
        RIGHT_FOOT = 14
    };

    std::vector<glm::vec3> testJoints = {
        {    0.0f, -720.0f, 1750.0f }, // HEAD
        {    0.0f, -540.0f, 1750.0f }, // NECK
        { -200.0f, -500.0f, 1750.0f }, // LEFT_SHOULDER
        {  200.0f, -500.0f, 1750.0f }, // RIGHT_SHOULDER
        { -330.0f, -240.0f, 1700.0f }, // LEFT_ELBOW
        {  330.0f, -310.0f, 1680.0f }, // RIGHT_ELBOW
        { -410.0f,  -40.0f, 1600.0f }, // LEFT_HAND
        {  430.0f, -540.0f, 1580.0f }, // RIGHT_HAND (raised wave)
        {    0.0f, -240.0f, 1750.0f }, // TORSO
        { -120.0f,   40.0f, 1750.0f }, // LEFT_HIP
        {  120.0f,   40.0f, 1750.0f }, // RIGHT_HIP
        { -140.0f,  440.0f, 1760.0f }, // LEFT_KNEE
        {  140.0f,  440.0f, 1760.0f }, // RIGHT_KNEE
        { -150.0f,  840.0f, 1780.0f }, // LEFT_FOOT
        {  150.0f,  840.0f, 1780.0f }  // RIGHT_FOOT
    };

    std::vector<Bone> testBones = {
        { HEAD, NECK },
        { NECK, LEFT_SHOULDER },
        { NECK, RIGHT_SHOULDER },
        { LEFT_SHOULDER, LEFT_ELBOW },
        { LEFT_ELBOW, LEFT_HAND },
        { RIGHT_SHOULDER, RIGHT_ELBOW },
        { RIGHT_ELBOW, RIGHT_HAND },
        { LEFT_SHOULDER, TORSO },
        { RIGHT_SHOULDER, TORSO },
        { NECK, TORSO },
        { TORSO, LEFT_HIP },
        { TORSO, RIGHT_HIP },
        { LEFT_HIP, RIGHT_HIP },
        { LEFT_HIP, LEFT_KNEE },
        { LEFT_KNEE, LEFT_FOOT },
        { RIGHT_HIP, RIGHT_KNEE },
        { RIGHT_KNEE, RIGHT_FOOT }
    };

    SetSkeleton(testJoints, testBones);
    usingTestSkeleton = true;
}

void PoseRenderer::UploadBuffersIfDirty()
{
    if (!buffersDirty || vao == 0)
    {
        return;
    }

    if (jointsMm.empty())
    {
        buffersDirty = false;
        return;
    }

    glBindVertexArray(vao);

    glBindBuffer(GL_ARRAY_BUFFER, jointVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(jointsMm.size() * sizeof(glm::vec3)),
                 jointsMm.empty() ? nullptr : jointsMm.data(),
                 GL_DYNAMIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, boneEbo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(boneIndices.size() * sizeof(uint32_t)),
                 boneIndices.empty() ? nullptr : boneIndices.data(),
                 GL_DYNAMIC_DRAW);

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    buffersDirty = false;
}

void PoseRenderer::Render(const glm::mat4& cameraMat, const glm::mat4& projMat)
{
    if (!enabled || !poseProg || vao == 0 || jointsMm.empty())
    {
        return;
    }

    GL_ERROR_CHECK("PoseRenderer::Render() begin");

    UploadBuffersIfDirty();

    const glm::mat4 viewMat = glm::inverse(cameraMat);
    const glm::mat4 mvpMat = projMat * viewMat * modelTransform;

    const GLboolean prevDepthTest = glIsEnabled(GL_DEPTH_TEST);
    const GLboolean prevBlend = glIsEnabled(GL_BLEND);
    const GLboolean prevProgramPointSize = glIsEnabled(GL_PROGRAM_POINT_SIZE);
    GLboolean prevDepthMask = GL_TRUE;
    glGetBooleanv(GL_DEPTH_WRITEMASK, &prevDepthMask);
    GLfloat prevLineWidth = 1.0f;
    glGetFloatv(GL_LINE_WIDTH, &prevLineWidth);

    GLfloat lineWidthRange[2] = {1.0f, 1.0f};
    glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, lineWidthRange);
    const float clampedLineWidth = std::clamp(boneLineWidth, lineWidthRange[0], lineWidthRange[1]);

    if (depthTestEnabled)
    {
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
    }
    else
    {
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
    }

    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_PROGRAM_POINT_SIZE);

    poseProg->Bind();
    poseProg->SetUniform("mvpMat", mvpMat);

    glBindVertexArray(vao);

    // 1. Render bones as line segments
    if (!boneIndices.empty())
    {
        glLineWidth(clampedLineWidth);
        poseProg->SetUniform("pointSize", 1.0f);
        poseProg->SetUniform("color", boneColor);
        poseProg->SetUniform("renderMode", 0);
        glDrawElements(GL_LINES, static_cast<GLsizei>(boneIndices.size()), GL_UNSIGNED_INT, nullptr);
    }

    // 2. Render joints as shaded spherical points
    poseProg->SetUniform("pointSize", jointPointSize);
    poseProg->SetUniform("color", jointColor);
    poseProg->SetUniform("renderMode", 1);
    glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(jointsMm.size()));

    glBindVertexArray(0);

    glLineWidth(prevLineWidth);
    glDepthMask(prevDepthMask);
    if (prevDepthTest) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
    if (!prevBlend) glDisable(GL_BLEND);
    if (!prevProgramPointSize) glDisable(GL_PROGRAM_POINT_SIZE);

    GL_ERROR_CHECK("PoseRenderer::Render() end");
}
