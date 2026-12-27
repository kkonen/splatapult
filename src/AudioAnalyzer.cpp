#include "AudioAnalyzer.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <unistd.h>

#include "core/log.h"

#ifdef HAVE_PULSEAUDIO
#include <pulse/pulseaudio.h>
#endif

namespace
{
constexpr float PI_F = 3.14159265358979323846f;

float TimeConstAlpha(float dtSec, float tauMs)
{
    if (tauMs <= 0.01f)
    {
        return 1.0f;
    }
    return 1.0f - std::exp(-dtSec / (tauMs * 0.001f));
}

bool ContainsCaseInsensitive(const std::string& haystack, const std::string& needle)
{
    if (needle.empty()) return false;
    auto toLower = [](unsigned char c) { return static_cast<char>(std::tolower(c)); };
    std::string h = haystack;
    std::string n = needle;
    std::transform(h.begin(), h.end(), h.begin(), toLower);
    std::transform(n.begin(), n.end(), n.begin(), toLower);
    return h.find(n) != std::string::npos;
}
} // namespace

void AudioAnalyzer::Biquad::ConfigureLowPass(float sampleRate, float cutoffHz, float q)
{
    const float w0 = 2.0f * PI_F * (cutoffHz / sampleRate);
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    b0 = ((1.0f - cw) * 0.5f) / a0;
    b1 = (1.0f - cw) / a0;
    b2 = ((1.0f - cw) * 0.5f) / a0;
    a1 = (-2.0f * cw) / a0;
    a2 = (1.0f - alpha) / a0;
    Reset();
}

void AudioAnalyzer::Biquad::ConfigureHighPass(float sampleRate, float cutoffHz, float q)
{
    const float w0 = 2.0f * PI_F * (cutoffHz / sampleRate);
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    b0 = ((1.0f + cw) * 0.5f) / a0;
    b1 = -(1.0f + cw) / a0;
    b2 = ((1.0f + cw) * 0.5f) / a0;
    a1 = (-2.0f * cw) / a0;
    a2 = (1.0f - alpha) / a0;
    Reset();
}

void AudioAnalyzer::Biquad::ConfigureBandPass(float sampleRate, float centerHz, float q)
{
    const float w0 = 2.0f * PI_F * (centerHz / sampleRate);
    const float cw = std::cos(w0);
    const float sw = std::sin(w0);
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    b0 = alpha / a0;
    b1 = 0.0f;
    b2 = -alpha / a0;
    a1 = (-2.0f * cw) / a0;
    a2 = (1.0f - alpha) / a0;
    Reset();
}

float AudioAnalyzer::Biquad::Process(float x)
{
    // Direct Form II Transposed
    const float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

struct AudioAnalyzer::Impl
{
#ifdef HAVE_PULSEAUDIO
    pa_threaded_mainloop* mainloop = nullptr;
    pa_context* context = nullptr;
    pa_stream* stream = nullptr;
    bool mainloopStarted = false;
    bool contextReady = false;
    bool contextFailed = false;
    bool enumDone = false;
    std::string defaultSourceName;
    std::vector<AudioDeviceInfo> probedDevices;

    static void ContextStateCb(pa_context* c, void* userdata)
    {
        auto* self = static_cast<AudioAnalyzer*>(userdata);
        if (!self || !self->impl) return;
        const pa_context_state_t st = pa_context_get_state(c);
        if (st == PA_CONTEXT_READY)
        {
            self->impl->contextReady = true;
            pa_threaded_mainloop_signal(self->impl->mainloop, 0);
        }
        else if (st == PA_CONTEXT_FAILED || st == PA_CONTEXT_TERMINATED)
        {
            self->impl->contextFailed = true;
            pa_threaded_mainloop_signal(self->impl->mainloop, 0);
        }
    }

    static void ServerInfoCb(pa_context*, const pa_server_info* info, void* userdata)
    {
        auto* self = static_cast<AudioAnalyzer*>(userdata);
        if (!self || !self->impl) return;
        if (info && info->default_source_name)
        {
            self->impl->defaultSourceName = info->default_source_name;
        }
        pa_threaded_mainloop_signal(self->impl->mainloop, 0);
    }

    static void SourceInfoCb(pa_context*, const pa_source_info* info, int eol, void* userdata)
    {
        auto* self = static_cast<AudioAnalyzer*>(userdata);
        if (!self || !self->impl) return;
        if (eol != 0)
        {
            self->impl->enumDone = true;
            pa_threaded_mainloop_signal(self->impl->mainloop, 0);
            return;
        }
        if (info && info->name)
        {
            AudioDeviceInfo dev;
            dev.name = info->name;
            dev.description = info->description ? info->description : info->name;
            dev.isMonitor = (info->monitor_of_sink != PA_INVALID_INDEX);
            dev.channels = static_cast<uint8_t>(std::clamp<int>(info->sample_spec.channels, 1, 8));
            self->impl->probedDevices.push_back(std::move(dev));
        }
    }

    static void StreamStateCb(pa_stream* s, void* userdata)
    {
        auto* self = static_cast<AudioAnalyzer*>(userdata);
        if (!self || !self->impl) return;
        const pa_stream_state_t st = pa_stream_get_state(s);
        if (st == PA_STREAM_READY || st == PA_STREAM_FAILED || st == PA_STREAM_TERMINATED)
        {
            pa_threaded_mainloop_signal(self->impl->mainloop, 0);
        }
    }

    static void StreamReadCb(pa_stream* s, size_t, void* userdata)
    {
        auto* self = static_cast<AudioAnalyzer*>(userdata);
        if (!self) return;

        while (pa_stream_readable_size(s) > 0)
        {
            const void* data = nullptr;
            size_t nbytes = 0;
            if (pa_stream_peek(s, &data, &nbytes) < 0)
            {
                break;
            }
            if (nbytes == 0)
            {
                break;
            }
            if (data != nullptr)
            {
                const int ch = std::max(1, self->activeStreamChannels.load(std::memory_order_acquire));
                const size_t frameCount = nbytes / (sizeof(int16_t) * static_cast<size_t>(ch));
                if (frameCount > 0)
                {
                    self->ProcessSamplesS16(static_cast<const int16_t*>(data), frameCount, ch);
                }
            }
            // Drop both real audio fragments and silent holes (data == nullptr, nbytes > 0)
            pa_stream_drop(s);
        }
    }
#endif
};

AudioAnalyzer::AudioAnalyzer()
    : impl(std::make_unique<Impl>())
{
    ResetDspState();
}

AudioAnalyzer::~AudioAnalyzer()
{
    Shutdown();
}

void AudioAnalyzer::ResetDspState()
{
    float hpHz = 45.0f;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        hpHz = config.highPassHz;
    }
    configuredHighPassHz = hpHz;
    if (hpHz > 1.0f)
    {
        // 4th-order (24 dB/oct) Linkwitz-Riley input high-pass to cleanly strip DC & sub-rumble
        inputHighPass1.ConfigureHighPass(static_cast<float>(SAMPLE_RATE), hpHz, 0.7071f);
        inputHighPass2.ConfigureHighPass(static_cast<float>(SAMPLE_RATE), hpHz, 0.7071f);
    }
    else
    {
        inputHighPass1.Reset();
        inputHighPass2.Reset();
    }

    // 4th-order (24 dB/oct) Low-pass for Bass (<= 220 Hz)
    lowFilter1.ConfigureLowPass(static_cast<float>(SAMPLE_RATE), 220.0f, 0.7071f);
    lowFilter2.ConfigureLowPass(static_cast<float>(SAMPLE_RATE), 220.0f, 0.7071f);

    // Steep Band-pass for Mid (220 Hz .. 1800 Hz, 24 dB/oct high cut so hi-hats/hiss never leak into transients)
    midHighPass.ConfigureHighPass(static_cast<float>(SAMPLE_RATE), 220.0f, 0.7071f);
    midLowPass1.ConfigureLowPass(static_cast<float>(SAMPLE_RATE), 1800.0f, 0.7071f);
    midLowPass2.ConfigureLowPass(static_cast<float>(SAMPLE_RATE), 1800.0f, 0.7071f);

    // High band (>= 2600 Hz)
    highFilter.ConfigureHighPass(static_cast<float>(SAMPLE_RATE), 2600.0f, 0.7071f);

    accTotalSq = 0.0;
    accLowSq = 0.0;
    accMidSq = 0.0;
    accHighSq = 0.0;
    accCount = 0;

    slowRmsEnv = 0.0f;
    prevLowRms = 0.0f;
    prevMidRms = 0.0f;
    prevHighRms = 0.0f;
    peakFollower = 0.002f;

    smoothTransient = 0.0f;
    smoothLow = 0.0f;
    smoothMid = 0.0f;
    smoothHigh = 0.0f;
    smoothRms = 0.0f;
}

bool AudioAnalyzer::Init(const std::string& preferredDevice)
{
    Shutdown();

#ifndef HAVE_PULSEAUDIO
    (void)preferredDevice;
    Log::W("AudioAnalyzer: built without PulseAudio support; running with audio reactivity disabled.\n");
    return false;
#else
    try
    {
        impl->mainloop = pa_threaded_mainloop_new();
        if (!impl->mainloop)
        {
            Log::W("AudioAnalyzer: failed to create PulseAudio mainloop; running without audio input.\n");
            Shutdown();
            return false;
        }

        pa_mainloop_api* api = pa_threaded_mainloop_get_api(impl->mainloop);
        impl->context = pa_context_new(api, "splatapult-audio");
        if (!impl->context)
        {
            Log::W("AudioAnalyzer: failed to create PulseAudio context; running without audio input.\n");
            Shutdown();
            return false;
        }

        pa_context_set_state_callback(impl->context, &Impl::ContextStateCb, this);

        if (pa_threaded_mainloop_start(impl->mainloop) < 0)
        {
            Log::W("AudioAnalyzer: failed to start PulseAudio mainloop; running without audio input.\n");
            Shutdown();
            return false;
        }
        impl->mainloopStarted = true;

        pa_threaded_mainloop_lock(impl->mainloop);

        const char* paServer = nullptr;
        const char* envPulse = std::getenv("PULSE_SERVER");
        if ((!envPulse || envPulse[0] == '\0') && access("/mnt/wslg/PulseServer", F_OK) == 0)
        {
            paServer = "unix:/mnt/wslg/PulseServer";
        }

        if (pa_context_connect(impl->context, paServer, PA_CONTEXT_NOAUTOSPAWN, nullptr) < 0)
        {
            pa_threaded_mainloop_unlock(impl->mainloop);
            Log::W("AudioAnalyzer: could not connect to PulseAudio server; running without audio input.\n");
            Shutdown();
            return false;
        }

        // Wait until PulseAudio context is ready or fails
        while (!impl->contextReady && !impl->contextFailed)
        {
            pa_threaded_mainloop_wait(impl->mainloop);
        }

        if (!impl->contextReady)
        {
            pa_threaded_mainloop_unlock(impl->mainloop);
            Log::W("AudioAnalyzer: PulseAudio server unavailable; running without audio input.\n");
            Shutdown();
            return false;
        }

        // Query default source name
        if (pa_operation* op = pa_context_get_server_info(impl->context, &Impl::ServerInfoCb, this))
        {
            while (pa_operation_get_state(op) == PA_OPERATION_RUNNING)
            {
                pa_threaded_mainloop_wait(impl->mainloop);
            }
            pa_operation_unref(op);
        }

        // Enumerate all available sources (both microphones and sink monitors/loopbacks)
        impl->probedDevices.clear();
        impl->enumDone = false;
        if (pa_operation* op = pa_context_get_source_info_list(impl->context, &Impl::SourceInfoCb, this))
        {
            while (!impl->enumDone && pa_operation_get_state(op) == PA_OPERATION_RUNNING)
            {
                pa_threaded_mainloop_wait(impl->mainloop);
            }
            pa_operation_unref(op);
        }

        if (impl->probedDevices.empty())
        {
            pa_threaded_mainloop_unlock(impl->mainloop);
            Log::W("AudioAnalyzer: no PulseAudio input or monitor devices found; running without audio input.\n");
            Shutdown();
            return false;
        }

        {
            std::lock_guard<std::mutex> lock(stateMutex);
            devices = impl->probedDevices;
        }

        // Choose initial device: preferredDevice > Roland/DUO-CAPTURE interface > default source > first available
        int chosenIdx = -1;
        if (!preferredDevice.empty())
        {
            for (size_t i = 0; i < impl->probedDevices.size(); ++i)
            {
                if (ContainsCaseInsensitive(impl->probedDevices[i].name, preferredDevice) ||
                    ContainsCaseInsensitive(impl->probedDevices[i].description, preferredDevice))
                {
                    chosenIdx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (chosenIdx < 0)
        {
            // Auto-prefer Roland DUO-CAPTURE EX hardware input if directly attached to Linux/WSL
            for (size_t i = 0; i < impl->probedDevices.size(); ++i)
            {
                if (!impl->probedDevices[i].isMonitor &&
                    (ContainsCaseInsensitive(impl->probedDevices[i].name, "DUO-CAPTURE") ||
                     ContainsCaseInsensitive(impl->probedDevices[i].description, "DUO-CAPTURE") ||
                     ContainsCaseInsensitive(impl->probedDevices[i].name, "Roland") ||
                     ContainsCaseInsensitive(impl->probedDevices[i].description, "Roland")))
                {
                    chosenIdx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (chosenIdx < 0 && !impl->defaultSourceName.empty())
        {
            for (size_t i = 0; i < impl->probedDevices.size(); ++i)
            {
                if (impl->probedDevices[i].name == impl->defaultSourceName)
                {
                    chosenIdx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (chosenIdx < 0)
        {
            chosenIdx = 0;
        }

        const bool streamOk = OpenStreamLocked(chosenIdx);
        pa_threaded_mainloop_unlock(impl->mainloop);

        if (!streamOk)
        {
            Log::W("AudioAnalyzer: failed to open audio capture stream; running without audio input.\n");
            Shutdown();
            return false;
        }

        Log::I("AudioAnalyzer: capturing from [%d/%zu] %s (%s) %uch [%s]%s\n",
               chosenIdx + 1, impl->probedDevices.size(),
               impl->probedDevices[chosenIdx].description.c_str(),
               impl->probedDevices[chosenIdx].name.c_str(),
               static_cast<unsigned>(impl->probedDevices[chosenIdx].channels),
               GetInputChannelName(GetInputChannel()),
               impl->probedDevices[chosenIdx].isMonitor ? " [Loopback]" : " [Input]");
        return true;
    }
    catch (const std::exception& e)
    {
        Log::W("AudioAnalyzer: exception during init (%s); running without audio input.\n", e.what());
        Shutdown();
        return false;
    }
    catch (...)
    {
        Log::W("AudioAnalyzer: unknown exception during init; running without audio input.\n");
        Shutdown();
        return false;
    }
#endif
}

bool AudioAnalyzer::OpenStreamLocked(int deviceIndex)
{
#ifndef HAVE_PULSEAUDIO
    (void)deviceIndex;
    return false;
#else
    if (!impl || !impl->context || !impl->contextReady)
    {
        return false;
    }
    if (deviceIndex < 0 || deviceIndex >= static_cast<int>(impl->probedDevices.size()))
    {
        return false;
    }

    CloseStreamLocked();
    ResetDspState();

    // Use the device's native channel count (1 for WSLg RDPSource, 2 for stereo interfaces
    // like Roland DUO-CAPTURE EX so Input 1 (Left) can be isolated without mono downmix).
    const uint8_t streamCh = static_cast<uint8_t>(std::clamp<int>(impl->probedDevices[deviceIndex].channels, 1, 2));
    activeStreamChannels.store(streamCh, std::memory_order_release);

    pa_sample_spec spec{};
    spec.format = PA_SAMPLE_S16LE;
    spec.rate = static_cast<uint32_t>(SAMPLE_RATE);
    spec.channels = streamCh;

    impl->stream = pa_stream_new(impl->context, "splatapult-capture", &spec, nullptr);
    if (!impl->stream)
    {
        return false;
    }

    pa_stream_set_state_callback(impl->stream, &Impl::StreamStateCb, this);
    pa_stream_set_read_callback(impl->stream, &Impl::StreamReadCb, this);

    // IMPORTANT for WSLg: use native S16LE, default buffer attributes (nullptr), and
    // PA_STREAM_NOFLAGS. Passing PA_STREAM_DONT_INHIBIT_AUTO_SUSPEND or tiny fragsize
    // causes PulseAudio to auto-suspend RDPSource while Weston's FreeRDP audin thread
    // is writing, killing Weston with SIGPIPE (breaking X connection :0).
    const char* devName = impl->probedDevices[deviceIndex].name.c_str();
    if (pa_stream_connect_record(impl->stream, devName, nullptr, PA_STREAM_NOFLAGS) < 0)
    {
        CloseStreamLocked();
        return false;
    }

    while (true)
    {
        const pa_stream_state_t st = pa_stream_get_state(impl->stream);
        if (st == PA_STREAM_READY)
        {
            break;
        }
        if (st == PA_STREAM_FAILED || st == PA_STREAM_TERMINATED)
        {
            CloseStreamLocked();
            return false;
        }
        pa_threaded_mainloop_wait(impl->mainloop);
    }

    {
        std::lock_guard<std::mutex> lock(stateMutex);
        activeDeviceIndex = deviceIndex;
        latestMetrics = AudioMetrics{};
        latestMetrics.isCapturing = true;
    }
    capturing.store(true, std::memory_order_release);
    return true;
#endif
}

void AudioAnalyzer::CloseStreamLocked()
{
    capturing.store(false, std::memory_order_release);
#ifdef HAVE_PULSEAUDIO
    if (impl && impl->stream)
    {
        pa_stream_set_read_callback(impl->stream, nullptr, nullptr);
        pa_stream_set_state_callback(impl->stream, nullptr, nullptr);
        pa_stream_disconnect(impl->stream);
        pa_stream_unref(impl->stream);
        impl->stream = nullptr;
    }
#endif
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        latestMetrics = AudioMetrics{};
    }
}

void AudioAnalyzer::Shutdown()
{
    capturing.store(false, std::memory_order_release);
    demoBeatEnabled.store(false, std::memory_order_release);

#ifdef HAVE_PULSEAUDIO
    if (impl)
    {
        if (impl->mainloop)
        {
            if (impl->mainloopStarted)
            {
                pa_threaded_mainloop_lock(impl->mainloop);
                CloseStreamLocked();
                if (impl->context)
                {
                    pa_context_set_state_callback(impl->context, nullptr, nullptr);
                    pa_context_disconnect(impl->context);
                    pa_context_unref(impl->context);
                    impl->context = nullptr;
                }
                pa_threaded_mainloop_unlock(impl->mainloop);
                pa_threaded_mainloop_stop(impl->mainloop);
                impl->mainloopStarted = false;
            }
            else if (impl->context)
            {
                pa_context_unref(impl->context);
                impl->context = nullptr;
            }
            pa_threaded_mainloop_free(impl->mainloop);
            impl->mainloop = nullptr;
        }
        impl->contextReady = false;
        impl->contextFailed = false;
        impl->enumDone = false;
        impl->probedDevices.clear();
    }
#endif

    {
        std::lock_guard<std::mutex> lock(stateMutex);
        devices.clear();
        activeDeviceIndex = -1;
        latestMetrics = AudioMetrics{};
    }
}

void AudioAnalyzer::ProcessSamplesS16(const int16_t* samples, size_t frameCount, int numChannels)
{
    if (!samples || frameCount == 0 || numChannels <= 0)
    {
        return;
    }

    const auto chMode = static_cast<AudioInputChannel>(inputChannel.load(std::memory_order_acquire));
    constexpr float INV_S16 = 1.0f / 32768.0f;
    constexpr size_t CHUNK = 512;
    float tmp[CHUNK];
    size_t offset = 0;

    while (offset < frameCount)
    {
        const size_t n = std::min(CHUNK, frameCount - offset);
        if (numChannels == 1)
        {
            for (size_t i = 0; i < n; ++i)
            {
                tmp[i] = static_cast<float>(samples[offset + i]) * INV_S16;
            }
        }
        else if (chMode == AudioInputChannel::Input1Left)
        {
            // Isolate Input 1 (Left channel, index 0) cleanly with zero Input 2 bleed/attenuation
            for (size_t i = 0; i < n; ++i)
            {
                tmp[i] = static_cast<float>(samples[(offset + i) * numChannels]) * INV_S16;
            }
        }
        else if (chMode == AudioInputChannel::Input2Right)
        {
            for (size_t i = 0; i < n; ++i)
            {
                tmp[i] = static_cast<float>(samples[(offset + i) * numChannels + 1]) * INV_S16;
            }
        }
        else
        {
            for (size_t i = 0; i < n; ++i)
            {
                const float l = static_cast<float>(samples[(offset + i) * numChannels]);
                const float r = static_cast<float>(samples[(offset + i) * numChannels + 1]);
                tmp[i] = 0.5f * (l + r) * INV_S16;
            }
        }

        ProcessSamples(tmp, n);
        offset += n;
    }
}

void AudioAnalyzer::ProcessSamples(const float* samples, size_t count)
{
    if (!samples || count == 0)
    {
        return;
    }

    AudioAnalyzerConfig cfg;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        cfg = config;
    }

    if (std::fabs(cfg.highPassHz - configuredHighPassHz) > 0.5f)
    {
        configuredHighPassHz = cfg.highPassHz;
        if (configuredHighPassHz > 1.0f)
        {
            inputHighPass1.ConfigureHighPass(static_cast<float>(SAMPLE_RATE), configuredHighPassHz, 0.7071f);
            inputHighPass2.ConfigureHighPass(static_cast<float>(SAMPLE_RATE), configuredHighPassHz, 0.7071f);
        }
        else
        {
            inputHighPass1.Reset();
            inputHighPass2.Reset();
        }
    }

    const bool useInputHpf = (configuredHighPassHz > 1.0f);
    const float hopDt = static_cast<float>(ANALYSIS_HOP) / static_cast<float>(SAMPLE_RATE);
    const float attackAlpha = TimeConstAlpha(hopDt, cfg.attackMs);
    const float releaseAlpha = TimeConstAlpha(hopDt, cfg.releaseMs);
    const float slowAlpha = TimeConstAlpha(hopDt, cfg.slowEnvMs);
    const float peakReleaseAlpha = TimeConstAlpha(hopDt, 1800.0f);

    for (size_t i = 0; i < count; ++i)
    {
        float x = std::clamp(samples[i], -1.0f, 1.0f);
        if (useInputHpf)
        {
            x = inputHighPass2.Process(inputHighPass1.Process(x));
        }
        const float lp = lowFilter2.Process(lowFilter1.Process(x));
        const float mp = midLowPass2.Process(midLowPass1.Process(midHighPass.Process(x)));
        const float hp = highFilter.Process(x);

        accTotalSq += static_cast<double>(x * x);
        accLowSq += static_cast<double>(lp * lp);
        accMidSq += static_cast<double>(mp * mp);
        accHighSq += static_cast<double>(hp * hp);
        ++accCount;

        if (accCount >= ANALYSIS_HOP)
        {
            const double invN = 1.0 / static_cast<double>(accCount);
            float rms = static_cast<float>(std::sqrt(accTotalSq * invN));
            float lowRms = static_cast<float>(std::sqrt(accLowSq * invN));
            float midRms = static_cast<float>(std::sqrt(accMidSq * invN));
            float highRms = static_cast<float>(std::sqrt(accHighSq * invN));

            accTotalSq = 0.0;
            accLowSq = 0.0;
            accMidSq = 0.0;
            accHighSq = 0.0;
            accCount = 0;

            const float unamplifiedRms = rms;
            const bool isAboveGate = (unamplifiedRms >= cfg.noiseFloor);

            // Gate quiet background noise floor before AGC / 5-second window transient detection
            if (!isAboveGate)
            {
                rms = 0.0f;
                lowRms = 0.0f;
                midRms = 0.0f;
                highRms = 0.0f;
            }

            // Adaptive peak follower for consistent dynamic range across quiet/loud sources
            // (WSLg RDPSource can deliver RMS around 0.0002-0.005 at normal room volume)
            if (isAboveGate)
            {
                if (rms > peakFollower)
                {
                    peakFollower += (rms - peakFollower) * 0.25f;
                }
                else
                {
                    peakFollower += (std::max(rms, std::max(0.0004f, cfg.noiseFloor * 1.5f)) - peakFollower) * peakReleaseAlpha;
                }
            }
            const float normScale = 1.0f / std::max(peakFollower, std::max(0.0004f, cfg.noiseFloor * 1.5f));

            // Bass + Mid ONLY transient detection (ignores high-frequency hiss, cymbals, and hi-hats)
            const float bassMidRms = std::sqrt(lowRms * lowRms + midRms * midRms);
            const float bassMidShare = bassMidRms / std::max(bassMidRms + highRms, 1e-6f);
            // Reject onset triggers dominated by high-frequency energy (e.g. hi-hat/cymbal step-click leakage)
            const float bassMidWeight = std::clamp((bassMidShare - 0.18f) / 0.27f, 0.0f, 1.0f);
            const float bassMidDelta = std::max(0.0f, bassMidRms - slowRmsEnv * 1.08f);
            const float lowFlux = std::max(0.0f, lowRms - prevLowRms);
            const float midFlux = std::max(0.0f, midRms - prevMidRms);
            const float rawTransientLin =
                (bassMidDelta * 1.5f + lowFlux * 2.0f + midFlux * 1.2f) * normScale * cfg.transientGain * bassMidWeight;
            const float rawTransient = std::clamp(std::pow(std::max(0.0f, rawTransientLin), 0.80f), 0.0f, 2.5f);

            slowRmsEnv += (bassMidRms - slowRmsEnv) * slowAlpha;
            prevLowRms = lowRms;
            prevMidRms = midRms;
            prevHighRms = highRms;

            const float rawLow = std::clamp(std::pow(std::max(0.0f, lowRms * normScale * cfg.bandGain), 0.80f), 0.0f, 2.5f);
            const float rawMid = std::clamp(std::pow(std::max(0.0f, midRms * normScale * cfg.bandGain), 0.80f), 0.0f, 2.5f);
            const float rawHigh = std::clamp(std::pow(std::max(0.0f, highRms * normScale * cfg.bandGain * 1.35f), 0.80f), 0.0f, 2.5f);
            const float rawRms = std::clamp(rms * normScale, 0.0f, 2.5f);

            auto smoothEnv = [&](float& state, float target)
            {
                const float a = (target > state) ? attackAlpha : releaseAlpha;
                state += (target - state) * a;
            };

            smoothEnv(smoothTransient, rawTransient);
            smoothEnv(smoothLow, rawLow);
            smoothEnv(smoothMid, rawMid);
            smoothEnv(smoothHigh, rawHigh);
            smoothEnv(smoothRms, rawRms);

            {
                std::lock_guard<std::mutex> lock(stateMutex);
                latestMetrics.transient = smoothTransient;
                latestMetrics.low = smoothLow;
                latestMetrics.mid = smoothMid;
                latestMetrics.high = smoothHigh;
                latestMetrics.rms = smoothRms;
                latestMetrics.rawRms = unamplifiedRms;
                latestMetrics.aboveGate = isAboveGate;
                latestMetrics.isCapturing = true;
            }
        }
    }
}

std::vector<AudioDeviceInfo> AudioAnalyzer::GetDevices() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    return devices;
}

int AudioAnalyzer::GetActiveDeviceIndex() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    return activeDeviceIndex;
}

std::string AudioAnalyzer::GetActiveDeviceName() const
{
    if (demoBeatEnabled.load(std::memory_order_acquire))
    {
        return "Demo Beat (120 BPM)";
    }
    std::lock_guard<std::mutex> lock(stateMutex);
    if (activeDeviceIndex >= 0 && activeDeviceIndex < static_cast<int>(devices.size()))
    {
        return devices[activeDeviceIndex].description;
    }
    return "None";
}

bool AudioAnalyzer::SelectDevice(int index)
{
#ifndef HAVE_PULSEAUDIO
    (void)index;
    return false;
#else
    if (!impl || !impl->mainloop || !impl->mainloopStarted || !impl->contextReady)
    {
        return false;
    }

    pa_threaded_mainloop_lock(impl->mainloop);
    const bool ok = OpenStreamLocked(index);
    std::string desc, name;
    bool isMon = false;
    size_t total = impl->probedDevices.size();
    if (ok && index >= 0 && index < static_cast<int>(total))
    {
        desc = impl->probedDevices[index].description;
        name = impl->probedDevices[index].name;
        isMon = impl->probedDevices[index].isMonitor;
    }
    pa_threaded_mainloop_unlock(impl->mainloop);

    if (ok)
    {
        Log::I("AudioAnalyzer: switched to [%d/%zu] %s (%s)%s\n",
               index + 1, total, desc.c_str(), name.c_str(), isMon ? " [Loopback]" : " [Mic]");
    }
    else
    {
        Log::W("AudioAnalyzer: failed to switch to audio device index %d.\n", index);
    }
    return ok;
#endif
}

bool AudioAnalyzer::SelectDeviceByName(const std::string& nameOrSubstring)
{
    int foundIdx = -1;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        for (size_t i = 0; i < devices.size(); ++i)
        {
            if (ContainsCaseInsensitive(devices[i].name, nameOrSubstring) ||
                ContainsCaseInsensitive(devices[i].description, nameOrSubstring))
            {
                foundIdx = static_cast<int>(i);
                break;
            }
        }
    }
    if (foundIdx < 0)
    {
        return false;
    }
    return SelectDevice(foundIdx);
}

void AudioAnalyzer::SetInputChannel(AudioInputChannel ch)
{
    inputChannel.store(static_cast<int>(ch), std::memory_order_release);
}

AudioInputChannel AudioAnalyzer::GetInputChannel() const
{
    return static_cast<AudioInputChannel>(inputChannel.load(std::memory_order_acquire));
}

AudioInputChannel AudioAnalyzer::CycleInputChannel()
{
    const int next = (inputChannel.load(std::memory_order_acquire) + 1) % 3;
    inputChannel.store(next, std::memory_order_release);
    const auto ch = static_cast<AudioInputChannel>(next);
    Log::I("AudioAnalyzer: input channel set to %s\n", GetInputChannelName(ch));
    return ch;
}

const char* AudioAnalyzer::GetInputChannelName(AudioInputChannel ch)
{
    switch (ch)
    {
    case AudioInputChannel::Input1Left:  return "In1(L)";
    case AudioInputChannel::Input2Right: return "In2(R)";
    case AudioInputChannel::MixLR:       return "Mix(L+R)";
    }
    return "In1(L)";
}

bool AudioAnalyzer::CycleDevice()
{
    int nextIdx = -1;
    bool enterDemo = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        if (demoBeatEnabled.load(std::memory_order_acquire))
        {
            demoBeatEnabled.store(false, std::memory_order_release);
            if (devices.empty())
            {
                Log::I("AudioAnalyzer: disabled Demo Beat (no hardware capture devices available).\n");
                return true;
            }
            nextIdx = 0;
        }
        else if (devices.empty())
        {
            enterDemo = true;
        }
        else if (activeDeviceIndex + 1 >= static_cast<int>(devices.size()))
        {
            enterDemo = true;
        }
        else
        {
            nextIdx = activeDeviceIndex + 1;
        }
    }

    if (enterDemo)
    {
        demoStartNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        demoBeatEnabled.store(true, std::memory_order_release);
        Log::I("AudioAnalyzer: switched to Demo Beat (120 BPM synthetic test signal)\n");
        return true;
    }

    return SelectDevice(nextIdx);
}

void AudioAnalyzer::SetConfig(const AudioAnalyzerConfig& cfg)
{
    std::lock_guard<std::mutex> lock(stateMutex);
    config = cfg;
}

AudioAnalyzerConfig AudioAnalyzer::GetConfig() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    return config;
}

void AudioAnalyzer::SetNoiseGate(float rawRmsThreshold)
{
    std::lock_guard<std::mutex> lock(stateMutex);
    config.noiseFloor = std::clamp(rawRmsThreshold, 0.0f, 0.5f);
}

float AudioAnalyzer::GetNoiseGate() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    return config.noiseFloor;
}

void AudioAnalyzer::SetHighPassHz(float cutoffHz)
{
    std::lock_guard<std::mutex> lock(stateMutex);
    config.highPassHz = std::clamp(cutoffHz, 0.0f, 500.0f);
}

float AudioAnalyzer::GetHighPassHz() const
{
    std::lock_guard<std::mutex> lock(stateMutex);
    return config.highPassHz;
}

AudioMetrics AudioAnalyzer::GetMetrics() const
{
    if (demoBeatEnabled.load(std::memory_order_acquire))
    {
        const uint64_t nowNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        const double tSec = static_cast<double>(nowNs - demoStartNs) * 1e-9;
        // 120 BPM = 2 beats/sec
        const double beatPhase = std::fmod(tSec * 2.0, 1.0);
        const double halfBeatPhase = std::fmod(tSec * 4.0, 1.0);
        const double barPhase = std::fmod(tSec * 1.0, 1.0);

        AudioMetrics m;
        m.low = static_cast<float>(std::exp(-beatPhase * 6.5));
        m.mid = static_cast<float>(std::exp(-std::fmod(barPhase + 0.5, 1.0) * 8.0));
        m.high = static_cast<float>(0.85 * std::exp(-halfBeatPhase * 12.0));
        // Bass + Mid only transient response
        m.transient = static_cast<float>(std::min(1.5, m.low * 1.15 + m.mid * 0.70));
        m.rms = static_cast<float>(0.35 + 0.55 * m.low);
        m.rawRms = 0.25f * m.rms;
        m.aboveGate = true;
        m.isCapturing = true;
        return m;
    }

    std::lock_guard<std::mutex> lock(stateMutex);
    return latestMetrics;
}
