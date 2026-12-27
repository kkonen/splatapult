#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

enum class AudioInputChannel
{
    Input1Left = 0,  // Channel 1 / Left (e.g. Roland DUO-CAPTURE EX Input 1)
    Input2Right = 1, // Channel 2 / Right
    MixLR = 2        // Mono mix of Left + Right
};

struct AudioDeviceInfo
{
    std::string name;        // Backend device name (e.g., "RDPSource", "RDPSink.monitor")
    std::string description; // Human-readable description
    bool isMonitor = false;  // True for system/desktop loopback monitor sources
    uint8_t channels = 1;    // Native channel count reported by PulseAudio
};

struct AudioMetrics
{
    float transient = 0.0f;  // 0.0 to 1.0+ onset / hit strength
    float low = 0.0f;        // Bass band (~20-250 Hz)
    float mid = 0.0f;        // Mid band (~250-2500 Hz)
    float high = 0.0f;       // High band (~2500+ Hz)
    float rms = 0.0f;        // Adaptive normalized RMS level
    float rawRms = 0.0f;     // Unamplified raw input RMS (0..1) for noise-gate comparison
    bool aboveGate = false;  // True when rawRms >= noiseFloor (or Demo Beat active)
    bool isCapturing = false;
};

struct AudioAnalyzerConfig
{
    float attackMs = 6.0f;       // Fast rise time on hits (ms)
    float releaseMs = 180.0f;    // Smooth release/decay time (ms)
    float slowEnvMs = 280.0f;    // Slow baseline follower for onset detection (ms)
    float noiseFloor = 0.0003f;  // Raw RMS noise gate threshold (adjustable via PgUp/PgDn)
    float highPassHz = 45.0f;    // Input high-pass cutoff (Hz) to strip DC/rumble (0 = disabled)
    float transientGain = 7.0f;  // Sensitivity multiplier for bass/mid transient onset strength
    float bandGain = 6.0f;       // Scaling for low/mid/high band envelopes
};

class AudioAnalyzer
{
public:
    AudioAnalyzer();
    ~AudioAnalyzer();

    AudioAnalyzer(const AudioAnalyzer&) = delete;
    AudioAnalyzer& operator=(const AudioAnalyzer&) = delete;

    // Initializes audio backend, enumerates capture sources (mics + loopback monitors),
    // and starts capturing from preferredDevice (or default source if empty).
    // Fails gracefully with a single non-fatal warning if unavailable.
    bool Init(const std::string& preferredDevice = "");

    // Cleanly stops capture and releases backend resources.
    void Shutdown();

    // Device enumeration & runtime switching (mic vs. desktop loopback/monitor).
    std::vector<AudioDeviceInfo> GetDevices() const;
    int GetActiveDeviceIndex() const;
    std::string GetActiveDeviceName() const;
    bool SelectDevice(int index);
    bool SelectDeviceByName(const std::string& nameOrSubstring);
    bool CycleDevice();

    // Channel selection for multi-channel interfaces (e.g. Roland DUO-CAPTURE EX Input 1 = Left)
    void SetInputChannel(AudioInputChannel ch);
    AudioInputChannel GetInputChannel() const;
    AudioInputChannel CycleInputChannel();
    static const char* GetInputChannelName(AudioInputChannel ch);

    void SetConfig(const AudioAnalyzerConfig& cfg);
    AudioAnalyzerConfig GetConfig() const;
    void SetNoiseGate(float rawRmsThreshold);
    float GetNoiseGate() const;
    void SetHighPassHz(float cutoffHz);
    float GetHighPassHz() const;

    // Non-blocking, thread-safe snapshot of the latest audio metrics.
    AudioMetrics GetMetrics() const;
    bool IsCapturing() const { return capturing.load(std::memory_order_acquire) || demoBeatEnabled.load(std::memory_order_acquire); }
    bool IsDemoBeatActive() const { return demoBeatEnabled.load(std::memory_order_acquire); }

private:
    struct Impl;
    std::unique_ptr<Impl> impl;

    void ProcessSamples(const float* samples, size_t count);
    void ProcessSamplesS16(const int16_t* samples, size_t frameCount, int numChannels);
    void ResetDspState();
    bool OpenStreamLocked(int deviceIndex);
    void CloseStreamLocked();

    // 2nd-order IIR biquad filter for real-time 3-band crossover
    struct Biquad
    {
        float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
        float a1 = 0.0f, a2 = 0.0f;
        float z1 = 0.0f, z2 = 0.0f;

        void Reset() { z1 = 0.0f; z2 = 0.0f; }
        void ConfigureLowPass(float sampleRate, float cutoffHz, float q = 0.70710678f);
        void ConfigureHighPass(float sampleRate, float cutoffHz, float q = 0.70710678f);
        void ConfigureBandPass(float sampleRate, float centerHz, float q = 0.70710678f);
        float Process(float x);
    };

    static constexpr int SAMPLE_RATE = 44100;
    static constexpr size_t ANALYSIS_HOP = 256; // ~5.8 ms per DSP update at 44.1 kHz

    // DSP state (accessed only from audio callback thread / under reset before stream start)
    Biquad inputHighPass1;
    Biquad inputHighPass2;
    float configuredHighPassHz = 45.0f;
    Biquad lowFilter1;
    Biquad lowFilter2;
    Biquad midHighPass;
    Biquad midLowPass1;
    Biquad midLowPass2;
    Biquad highFilter;

    double accTotalSq = 0.0;
    double accLowSq = 0.0;
    double accMidSq = 0.0;
    double accHighSq = 0.0;
    size_t accCount = 0;

    float slowRmsEnv = 0.0f;
    float prevLowRms = 0.0f;
    float prevMidRms = 0.0f;
    float prevHighRms = 0.0f;
    float peakFollower = 0.05f;

    float smoothTransient = 0.0f;
    float smoothLow = 0.0f;
    float smoothMid = 0.0f;
    float smoothHigh = 0.0f;
    float smoothRms = 0.0f;

    mutable std::mutex stateMutex;
    AudioMetrics latestMetrics;
    AudioAnalyzerConfig config;
    std::vector<AudioDeviceInfo> devices;
    int activeDeviceIndex = -1;

    std::atomic<bool> capturing{false};
    std::atomic<bool> demoBeatEnabled{false};
    std::atomic<int> inputChannel{static_cast<int>(AudioInputChannel::Input1Left)};
    std::atomic<int> activeStreamChannels{1};
    uint64_t demoStartNs = 0;
};
