/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

#include "splatrenderer.h"

#ifdef __ANDROID__
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES3/gl3ext.h>
#else
#include <GL/glew.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <glm/gtc/matrix_transform.hpp>

#ifdef TRACY_ENABLE
#include <tracy/Tracy.hpp>
#else
#define ZoneScoped
#define ZoneScopedNC(NAME, COLOR)
#endif

#include "core/image.h"
#include "core/log.h"
#include "core/texture.h"
#include "core/util.h"

#include "radix_sort.hpp"

static const uint32_t NUM_BLOCKS_PER_WORKGROUP = 1024;

static void SetupAttrib(int loc, const BinaryAttribute& attrib, int32_t count, size_t stride)
{
    assert(attrib.type == BinaryAttribute::Type::Float);
    glVertexAttribPointer(loc, count, GL_FLOAT, GL_FALSE, (uint32_t)stride, (void*)attrib.offset);
    glEnableVertexAttribArray(loc);
}

SplatRenderer::SplatRenderer()
{
}

SplatRenderer::~SplatRenderer()
{
}

const char* SplatRenderer::GetAudioModeName(AudioModulationMode mode)
{
    switch (mode)
    {
    case AudioModulationMode::Off:                      return "Off";
    case AudioModulationMode::TransientMorph:           return "3-View Beat Blend";
    case AudioModulationMode::TransientMorphComplement: return "3-View + Neon";
    case AudioModulationMode::GlobalPulse:              return "Global Pulse";
    case AudioModulationMode::PerGaussian:              return "Per-Gaussian";
    }
    return "Unknown";
}

bool SplatRenderer::Init(std::shared_ptr<GaussianCloud> gaussianCloud,
                         bool isFramebufferSRGBEnabledIn, bool useRgcSortOverrideIn)
{
    ZoneScopedNC("SplatRenderer::Init()", tracy::Color::Blue);
    GL_ERROR_CHECK("SplatRenderer::Init() begin");

    isFramebufferSRGBEnabled = isFramebufferSRGBEnabledIn;
    useRgcSortOverride = useRgcSortOverrideIn;

    splatProg = std::make_shared<Program>();
    if (isFramebufferSRGBEnabled || gaussianCloud->HasFullSH())
    {
        std::string defines = "";
        if (isFramebufferSRGBEnabled)
        {
            defines += "#define FRAMEBUFFER_SRGB\n";
        }
        if (gaussianCloud->HasFullSH())
        {
            defines += "#define FULL_SH\n";
        }
        splatProg->AddMacro("DEFINES", defines);
    }
    if (!splatProg->LoadVertGeomFrag("shader/splat_vert.glsl", "shader/splat_geom.glsl", "shader/splat_frag.glsl"))
    {
        Log::E("Error loading splat shaders!\n");
        return false;
    }

    preSortProg = std::make_shared<Program>();
    if (!preSortProg->LoadCompute("shader/presort_compute.glsl"))
    {
        Log::E("Error loading pre-sort compute shader!\n");
        return false;
    }

    bool useMultiRadixSort = GLEW_KHR_shader_subgroup && !useRgcSortOverride;

    if (useMultiRadixSort)
    {
        sortProg = std::make_shared<Program>();
        if (!sortProg->LoadCompute("shader/multi_radixsort.glsl"))
        {
            Log::E("Error loading sort compute shader!\n");
            return false;
        }

        histogramProg = std::make_shared<Program>();
        if (!histogramProg->LoadCompute("shader/multi_radixsort_histograms.glsl"))
        {
            Log::E("Error loading histogram compute shader!\n");
            return false;
        }
    }

    // build posVec (storing real opacity in w so invisible splats can be skipped during sort)
    size_t numGaussians = gaussianCloud->GetNumGaussians();
    posVec.reserve(numGaussians);
    gaussianCloud->ForEachPosWithAlpha([this](const float* pos)
    {
        posVec.emplace_back(glm::vec4(pos[0], pos[1], pos[2], pos[3]));
    });

    BuildVertexArrayObject(gaussianCloud);

    depthVec.resize(numGaussians);
    useCpuBucketSort = !useMultiRadixSort;
    hasValidSort = false;

    if (useMultiRadixSort)
    {
        Log::I("using multi_radixsort.glsl\n");

        keyBuffer = std::make_shared<BufferObject>(GL_SHADER_STORAGE_BUFFER, depthVec, GL_DYNAMIC_STORAGE_BIT);
        keyBuffer2 = std::make_shared<BufferObject>(GL_SHADER_STORAGE_BUFFER, depthVec, GL_DYNAMIC_STORAGE_BIT);

        const uint32_t NUM_ELEMENTS = static_cast<uint32_t>(numGaussians);
        const uint32_t NUM_WORKGROUPS = (NUM_ELEMENTS + numBlocksPerWorkgroup - 1) / numBlocksPerWorkgroup;
        const uint32_t RADIX_SORT_BINS = 256;

        std::vector<uint32_t> histogramVec(NUM_WORKGROUPS * RADIX_SORT_BINS, 0);
        histogramBuffer = std::make_shared<BufferObject>(GL_SHADER_STORAGE_BUFFER, histogramVec, GL_DYNAMIC_STORAGE_BIT);

        valBuffer = std::make_shared<BufferObject>(GL_SHADER_STORAGE_BUFFER, indexVec, GL_DYNAMIC_STORAGE_BIT);
        valBuffer2 = std::make_shared<BufferObject>(GL_SHADER_STORAGE_BUFFER, indexVec, GL_DYNAMIC_STORAGE_BIT);
        posBuffer = std::make_shared<BufferObject>(GL_SHADER_STORAGE_BUFFER, posVec);

        atomicCounterVec.resize(1, 0);
        atomicCounterBuffer = std::make_shared<BufferObject>(GL_ATOMIC_COUNTER_BUFFER, atomicCounterVec, GL_DYNAMIC_STORAGE_BIT | GL_MAP_READ_BIT);
    }
    else
    {
        Log::I("using fast O(N) 16-bit CPU bucket sort (double-buffered EBO)\n");
        cpuVisibleIndices.resize(numGaussians);
        cpuVisibleBuckets.resize(numGaussians);
        cpuSortedIndices.resize(numGaussians);
        cpuBucketCounts.resize(65536, 0);
        cpuIndexBuffers[0] = splatVao->GetElementBuffer();
        cpuIndexBuffers[1] = std::make_shared<BufferObject>(GL_ELEMENT_ARRAY_BUFFER, indexVec, GL_DYNAMIC_STORAGE_BIT);
        cpuIndexBufIdx = 0;
    }

    GL_ERROR_CHECK("SplatRenderer::Init() end");

    return true;
}

void SplatRenderer::Sort(const glm::mat4& cameraMat, const glm::mat4& projMat,
                         const glm::vec4& viewport, const glm::vec2& nearFar)
{
    ZoneScoped;
    (void)viewport;

    GL_ERROR_CHECK("SplatRenderer::Sort() begin");

    // Skip redundant re-sorting when camera pose and projection barely changed
    const glm::vec3 camPos = glm::vec3(cameraMat[3]);
    const glm::vec3 camFwd = glm::normalize(-glm::vec3(cameraMat[2]));
    if (hasValidSort)
    {
        const float posDelta2 = glm::dot(camPos - lastSortCamPos, camPos - lastSortCamPos);
        const float fwdDot = glm::dot(camFwd, lastSortCamFwd);
        const bool projSame = (std::fabs(projMat[0][0] - lastSortProjMat[0][0]) < 1e-4f &&
                               std::fabs(projMat[1][1] - lastSortProjMat[1][1]) < 1e-4f);
        if (projSame && posDelta2 < (0.004f * 0.004f) && fwdDot > 0.99996f)
        {
            return;
        }
    }
    lastSortCamPos = camPos;
    lastSortCamFwd = camFwd;
    lastSortProjMat = projMat;
    hasValidSort = true;

    const size_t numPoints = posVec.size();
    const glm::mat4 modelViewMat = glm::inverse(cameraMat);

    if (useCpuBucketSort)
    {
        // Fast O(N) frustum cull + 1-pass 16-bit depth bucket sort (65,536 depth bins, back-to-front)
        const glm::mat4 mvp = projMat * modelViewMat;
        const float m00 = mvp[0][0], m10 = mvp[1][0], m20 = mvp[2][0], m30 = mvp[3][0];
        const float m01 = mvp[0][1], m11 = mvp[1][1], m21 = mvp[2][1], m31 = mvp[3][1];
        const float m03 = mvp[0][3], m13 = mvp[1][3], m23 = mvp[2][3], m33 = mvp[3][3];

        constexpr uint32_t NUM_BUCKETS = 65536u;
        constexpr float CLIP = 1.35f;
        const float zNear = std::max(nearFar.x, 0.01f);
        const float zFar = std::max(nearFar.y, zNear + 1.0f);
        // Log-compressed depth quantization gives fine precision near the camera and huge range far away
        const float logMin = std::log2(zNear);
        const float invLogSpan = static_cast<float>(NUM_BUCKETS - 1u) / (std::log2(zFar) - logMin);

        std::memset(cpuBucketCounts.data(), 0, NUM_BUCKETS * sizeof(uint32_t));

        uint32_t visCount = 0;
        const glm::vec4* __restrict posPtr = posVec.data();
        uint32_t* __restrict visIdx = cpuVisibleIndices.data();
        uint16_t* __restrict visBkt = cpuVisibleBuckets.data();
        uint32_t* __restrict counts = cpuBucketCounts.data();

        for (uint32_t i = 0; i < static_cast<uint32_t>(numPoints); ++i)
        {
            const glm::vec4 p = posPtr[i];
            if (p.w <= (1.0f / 255.0f))
            {
                continue;
            }
            const float w = m03 * p.x + m13 * p.y + m23 * p.z + m33;
            if (w <= zNear || w >= zFar)
            {
                continue;
            }
            const float clipLimit = CLIP * w;
            const float cx = m00 * p.x + m10 * p.y + m20 * p.z + m30;
            if (cx < -clipLimit || cx > clipLimit)
            {
                continue;
            }
            const float cy = m01 * p.x + m11 * p.y + m21 * p.z + m31;
            if (cy < -clipLimit || cy > clipLimit)
            {
                continue;
            }

            // Fast IEEE-754 float log2 approximation (accurate to ~0.04, monotonic -> exact depth order!)
            uint32_t wBits;
            std::memcpy(&wBits, &w, sizeof(uint32_t));
            const float approxLog2 = static_cast<float>(wBits) * (1.0f / 8388608.0f) - 127.0f;
            int q = static_cast<int>((approxLog2 - logMin) * invLogSpan);
            if (q < 0) q = 0;
            else if (q >= static_cast<int>(NUM_BUCKETS)) q = static_cast<int>(NUM_BUCKETS - 1u);

            // Invert bucket so farthest Gaussians sort first (back-to-front alpha blending)
            const uint16_t bucket = static_cast<uint16_t>((NUM_BUCKETS - 1u) - static_cast<uint32_t>(q));
            visIdx[visCount] = i;
            visBkt[visCount] = bucket;
            counts[bucket]++;
            ++visCount;
        }

        sortCount = visCount;
        if (sortCount == 0)
        {
            return;
        }

        // Exclusive prefix sum over 65,536 buckets
        uint32_t offset = 0;
        for (uint32_t b = 0; b < NUM_BUCKETS; ++b)
        {
            const uint32_t c = counts[b];
            counts[b] = offset;
            offset += c;
        }

        // Scatter into sorted index array
        uint32_t* __restrict sortedOut = cpuSortedIndices.data();
        for (uint32_t k = 0; k < visCount; ++k)
        {
            sortedOut[counts[visBkt[k]]++] = visIdx[k];
        }

        // Double-buffered EBO upload avoids stalling the GPU while the previous frame draws
        cpuIndexBufIdx = 1 - cpuIndexBufIdx;
        auto& activeEbo = cpuIndexBuffers[cpuIndexBufIdx];
        splatVao->SetElementBuffer(activeEbo);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, activeEbo->GetObj());
        glBufferSubData(GL_ELEMENT_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(sortCount * sizeof(uint32_t)), sortedOut);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);

        GL_ERROR_CHECK("SplatRenderer::Sort() cpu-bucket-sort");
        return;
    }

    bool useMultiRadixSort = GLEW_KHR_shader_subgroup && !useRgcSortOverride;

    // 24 bit radix sort still has some artifacts on some datasets, so use 32 bit sort.
    //const uint32_t NUM_BYTES = useMultiRadixSort ? 3 : 4;
    //const uint32_t MAX_DEPTH = useMultiRadixSort ? 16777215 : std::numeric_limits<uint32_t>::max();
    const uint32_t NUM_BYTES = 4;
    const uint32_t MAX_DEPTH = std::numeric_limits<uint32_t>::max();

    {
        ZoneScopedNC("pre-sort", tracy::Color::Red4);

        preSortProg->Bind();
        preSortProg->SetUniform("modelViewProj", projMat * modelViewMat);
        preSortProg->SetUniform("nearFar", nearFar);
        preSortProg->SetUniform("keyMax", MAX_DEPTH);

        // reset counter back to zero
        atomicCounterVec[0] = 0;
        atomicCounterBuffer->Update(atomicCounterVec);

        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, posBuffer->GetObj());  // readonly
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, keyBuffer->GetObj());  // writeonly
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, valBuffer->GetObj());  // writeonly
        glBindBufferBase(GL_ATOMIC_COUNTER_BUFFER, 4, atomicCounterBuffer->GetObj());

        const int LOCAL_SIZE = 256;
        glDispatchCompute(((GLuint)numPoints + (LOCAL_SIZE - 1)) / LOCAL_SIZE, 1, 1); // Assuming LOCAL_SIZE threads per group
        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_ATOMIC_COUNTER_BARRIER_BIT);

        GL_ERROR_CHECK("SplatRenderer::Sort() pre-sort");
    }

    {
        ZoneScopedNC("get-count", tracy::Color::Green);

        atomicCounterBuffer->Read(atomicCounterVec);
        sortCount = atomicCounterVec[0];

        assert(sortCount <= (uint32_t)numPoints);

        GL_ERROR_CHECK("SplatRenderer::Render() get-count");
    }

    if (sortCount == 0)
    {
        return;
    }

    if (useMultiRadixSort)
    {
        ZoneScopedNC("sort", tracy::Color::Red4);

        const uint32_t NUM_ELEMENTS = static_cast<uint32_t>(sortCount);
        const uint32_t NUM_WORKGROUPS = (NUM_ELEMENTS + numBlocksPerWorkgroup - 1) / numBlocksPerWorkgroup;

        sortProg->Bind();
        sortProg->SetUniform("g_num_elements", NUM_ELEMENTS);
        sortProg->SetUniform("g_num_workgroups", NUM_WORKGROUPS);
        sortProg->SetUniform("g_num_blocks_per_workgroup", numBlocksPerWorkgroup);

        histogramProg->Bind();
        histogramProg->SetUniform("g_num_elements", NUM_ELEMENTS);
        //histogramProg->SetUniform("g_num_workgroups", NUM_WORKGROUPS);
        histogramProg->SetUniform("g_num_blocks_per_workgroup", numBlocksPerWorkgroup);

        for (uint32_t i = 0; i < NUM_BYTES; i++)
        {
            histogramProg->Bind();
            histogramProg->SetUniform("g_shift", 8 * i);

            if (i == 0 || i == 2)
            {
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, keyBuffer->GetObj());
            }
            else
            {
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, keyBuffer2->GetObj());
            }
            glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, histogramBuffer->GetObj());

            glDispatchCompute(NUM_WORKGROUPS, 1, 1);

            glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

            sortProg->Bind();
            sortProg->SetUniform("g_shift", 8 * i);

            if ((i % 2) == 0)  // even
            {
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, keyBuffer->GetObj());
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, keyBuffer2->GetObj());
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, valBuffer->GetObj());
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, valBuffer2->GetObj());
            }
            else  // odd
            {
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, keyBuffer2->GetObj());
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, keyBuffer->GetObj());
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, valBuffer2->GetObj());
                glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, valBuffer->GetObj());
            }
            glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, histogramBuffer->GetObj());

            glDispatchCompute(NUM_WORKGROUPS, 1, 1);

            glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
        }

        GL_ERROR_CHECK("SplatRenderer::Sort() sort");

        // indicate if keys are sorted properly or not.
        if (false)
        {
            std::vector<uint32_t> sortedKeyVec(numPoints, 0);
            keyBuffer->Read(sortedKeyVec);

            GL_ERROR_CHECK("SplatRenderer::Sort() READ buffer");

            bool sorted = true;
            for (uint32_t i = 1; i < sortCount; i++)
            {
                if (sortedKeyVec[i - 1] > sortedKeyVec[i])
                {
                    sorted = false;
                    break;
                }
            }

            printf("%s", sorted ? "o" : "x");
        }
    }
    else
    {
        ZoneScopedNC("sort", tracy::Color::Red4);
        sorter->sort(keyBuffer->GetObj(), valBuffer->GetObj(), sortCount);
        GL_ERROR_CHECK("SplatRenderer::Sort() rgc sort");
    }

    {
        ZoneScopedNC("copy-sorted", tracy::Color::DarkGreen);

        if (useMultiRadixSort && (NUM_BYTES % 2) == 1)  // odd
        {
            glBindBuffer(GL_COPY_READ_BUFFER, valBuffer2->GetObj());
        }
        else
        {
            glBindBuffer(GL_COPY_READ_BUFFER, valBuffer->GetObj());
        }
        glBindBuffer(GL_COPY_WRITE_BUFFER, splatVao->GetElementBuffer()->GetObj());
        glCopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER, 0, 0, sortCount * sizeof(uint32_t));

        GL_ERROR_CHECK("SplatRenderer::Sort() copy-sorted");
    }
}


void SplatRenderer::Render(const glm::mat4& cameraMat, const glm::mat4& projMat,
                           const glm::vec4& viewport, const glm::vec2& nearFar)
{
    ZoneScoped;

    if (sortCount == 0)
    {
        return;
    }

    GL_ERROR_CHECK("SplatRenderer::Render() begin");

    {
        ZoneScopedNC("draw", tracy::Color::Red4);
        float width = viewport.z;
        float height = viewport.w;
        float aspectRatio = width / height;
        glm::mat4 viewMat = glm::inverse(cameraMat);
        glm::vec3 eye = glm::vec3(cameraMat[3]);

        splatProg->Bind();
        splatProg->SetUniform("viewMat", viewMat);
        splatProg->SetUniform("projMat", projMat);
        splatProg->SetUniform("viewport", viewport);
        splatProg->SetUniform("projParams", glm::vec4(0.0f, nearFar.x, nearFar.y, 0.0f));
        splatProg->SetUniform("eye", eye);
        splatProg->SetUniform("uAudioMode", audioMod.mode == AudioModulationMode::Off ? 0 : 1);
        splatProg->SetUniform("uAudioTransient", audioMod.transient);
        splatProg->SetUniform("uAudioLow", audioMod.low);
        splatProg->SetUniform("uAudioMid", audioMod.mid);
        splatProg->SetUniform("uAudioHigh", audioMod.high);
        splatProg->SetUniform("uAudioIntensity", audioMod.intensity);
        splatProg->SetUniform("uAudioGlobalWeight", audioMod.globalWeight);
        splatProg->SetUniform("uAudioPerGaussWeight", audioMod.perGaussWeight);
        splatProg->SetUniform("uAudioComplementWeight", audioMod.complementWeight);

        GLboolean prevDepthMask = GL_TRUE;
        glGetBooleanv(GL_DEPTH_WRITEMASK, &prevDepthMask);
        glDepthMask(GL_FALSE);

        splatVao->Bind();
        glDrawElements(GL_POINTS, sortCount, GL_UNSIGNED_INT, nullptr);
        splatVao->Unbind();

        glDepthMask(prevDepthMask);

        GL_ERROR_CHECK("SplatRenderer::Render() draw");
    }
}

void SplatRenderer::BuildVertexArrayObject(std::shared_ptr<GaussianCloud> gaussianCloud)
{
    splatVao = std::make_shared<VertexArrayObject>();

    // allocate large buffer to hold interleaved vertex data
    gaussianDataBuffer = std::make_shared<BufferObject>(GL_ARRAY_BUFFER,
                                                        gaussianCloud->GetRawDataPtr(),
                                                        gaussianCloud->GetTotalSize(), 0);

    const size_t numGaussians = gaussianCloud->GetNumGaussians();

    // build element array
    indexVec.reserve(numGaussians);
    assert(numGaussians <= std::numeric_limits<uint32_t>::max());
    for (uint32_t i = 0; i < (uint32_t)numGaussians; i++)
    {
        indexVec.push_back(i);
    }
    auto indexBuffer = std::make_shared<BufferObject>(GL_ELEMENT_ARRAY_BUFFER, indexVec, GL_DYNAMIC_STORAGE_BIT);

    splatVao->Bind();
    gaussianDataBuffer->Bind();

    const size_t stride = gaussianCloud->GetStride();
    SetupAttrib(splatProg->GetAttribLoc("position"), gaussianCloud->GetPosWithAlphaAttrib(), 4, stride);
    SetupAttrib(splatProg->GetAttribLoc("r_sh0"), gaussianCloud->GetR_SH0Attrib(), 4, stride);
    SetupAttrib(splatProg->GetAttribLoc("g_sh0"), gaussianCloud->GetG_SH0Attrib(), 4, stride);
    SetupAttrib(splatProg->GetAttribLoc("b_sh0"), gaussianCloud->GetB_SH0Attrib(), 4, stride);
    if (gaussianCloud->HasFullSH())
    {
        SetupAttrib(splatProg->GetAttribLoc("r_sh1"), gaussianCloud->GetR_SH1Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("r_sh2"), gaussianCloud->GetR_SH2Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("r_sh3"), gaussianCloud->GetR_SH3Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("g_sh1"), gaussianCloud->GetG_SH1Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("g_sh2"), gaussianCloud->GetG_SH2Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("g_sh3"), gaussianCloud->GetG_SH3Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("b_sh1"), gaussianCloud->GetB_SH1Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("b_sh2"), gaussianCloud->GetB_SH2Attrib(), 4, stride);
        SetupAttrib(splatProg->GetAttribLoc("b_sh3"), gaussianCloud->GetB_SH3Attrib(), 4, stride);
    }
    SetupAttrib(splatProg->GetAttribLoc("cov3_col0"), gaussianCloud->GetCov3_Col0Attrib(), 3, stride);
    SetupAttrib(splatProg->GetAttribLoc("cov3_col1"), gaussianCloud->GetCov3_Col1Attrib(), 3, stride);
    SetupAttrib(splatProg->GetAttribLoc("cov3_col2"), gaussianCloud->GetCov3_Col2Attrib(), 3, stride);

    splatVao->SetElementBuffer(indexBuffer);
    gaussianDataBuffer->Unbind();
}
