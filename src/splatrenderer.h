/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

#pragma once

#include <glm/glm.hpp>
#include <memory>
#include <stdint.h>
#include <vector>

#include "core/program.h"
#include "core/vertexbuffer.h"

#include "gaussiancloud.h"

namespace rgc::radix_sort
{
    struct sorter;
}

class SplatRenderer
{
public:
    enum class AudioModulationMode
    {
        Off = 0,
        TransientMorph = 1,
        TransientMorphComplement = 2,
        GlobalPulse = 3,
        PerGaussian = 4
    };

    struct AudioModulationParams
    {
        AudioModulationMode mode = AudioModulationMode::Off;
        float transient = 0.0f;
        float low = 0.0f;
        float mid = 0.0f;
        float high = 0.0f;
        float intensity = 1.0f;
        float globalWeight = 0.0f;
        float perGaussWeight = 0.0f;
        float complementWeight = 0.0f;
    };

    SplatRenderer();
    ~SplatRenderer();

    void SetAudioModulation(const AudioModulationParams& params) { audioMod = params; }
    const AudioModulationParams& GetAudioModulation() const { return audioMod; }
    static const char* GetAudioModeName(AudioModulationMode mode);

    bool Init(std::shared_ptr<GaussianCloud> gaussianCloud,
              bool isFramebufferSRGBEnabledIn, bool useRgcSortOverrideIn);

    void Sort(const glm::mat4& cameraMat, const glm::mat4& projMat,
              const glm::vec4& viewport, const glm::vec2& nearFar);

    // viewport = (x, y, width, height)
    void Render(const glm::mat4& cameraMat, const glm::mat4& projMat,
                const glm::vec4& viewport, const glm::vec2& nearFar);
public:
    uint32_t numBlocksPerWorkgroup = 1024;
protected:
    void BuildVertexArrayObject(std::shared_ptr<GaussianCloud> gaussianCloud);

    std::shared_ptr<rgc::radix_sort::sorter> sorter;
    std::shared_ptr<Program> splatProg;
    std::shared_ptr<Program> preSortProg;
    std::shared_ptr<Program> histogramProg;
    std::shared_ptr<Program> sortProg;
    std::shared_ptr<VertexArrayObject> splatVao;

    std::vector<uint32_t> indexVec;
    std::vector<uint32_t> depthVec;
    std::vector<glm::vec4> posVec;
    std::vector<uint32_t> atomicCounterVec;

    // Fast O(N) 1-pass 16-bit CPU bucket sort scratch buffers (used when KHR_shader_subgroup is unavailable)
    std::vector<uint32_t> cpuVisibleIndices;
    std::vector<uint16_t> cpuVisibleBuckets;
    std::vector<uint32_t> cpuBucketCounts;
    std::vector<uint32_t> cpuSortedIndices;
    std::shared_ptr<BufferObject> cpuIndexBuffers[2];
    int cpuIndexBufIdx = 0;
    bool useCpuBucketSort = false;
    bool hasValidSort = false;
    glm::vec3 lastSortCamPos = glm::vec3(0.0f);
    glm::vec3 lastSortCamFwd = glm::vec3(0.0f, 0.0f, -1.0f);
    glm::mat4 lastSortProjMat = glm::mat4(0.0f);

    std::shared_ptr<BufferObject> gaussianDataBuffer;
    std::shared_ptr<BufferObject> keyBuffer;
    std::shared_ptr<BufferObject> keyBuffer2;
    std::shared_ptr<BufferObject> histogramBuffer;
    std::shared_ptr<BufferObject> valBuffer;
    std::shared_ptr<BufferObject> valBuffer2;
    std::shared_ptr<BufferObject> posBuffer;
    std::shared_ptr<BufferObject> atomicCounterBuffer;

    uint32_t sortCount;
    bool isFramebufferSRGBEnabled;
    bool useRgcSortOverride;
    AudioModulationParams audioMod;
};
