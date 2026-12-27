# ASUS Xtion Pro (OpenNI2) Depth Overlay & 3D Pose Integration

This document summarizes the ASUS Xtion Pro depth-camera overlay, 3D pose skeleton rendering, live calibration controls, and safe `.ply`-only operation integrated into Splatapult on Linux/WSL2.

---

## Architecture Overview

- **`XtionCamera`** (`src/XtionCamera.h`, `src/XtionCamera.cpp`)
  - Initializes OpenNI2, checks for connected sensors, opens the default depth stream at `640x480` (16-bit millimeters, mirroring disabled), and captures frames on a background thread using `openni::OpenNI::waitForAnyStream` with a 100 ms timeout for clean shutdown.
  - Exposes non-blocking, thread-safe `getLatestDepthFrame()` / `getLatestDepthFrameIfNewer()` and `getIntrinsics()` (`fx`, `fy`, `cx`, `cy`, derived from the active stream FOV or falling back to standard ASUS Xtion Pro 640×480 defaults `fx = fy = 570.3422`, `cx = 320.0`, `cy = 240.0`).
  - **Graceful `.ply`-only fallback:** If OpenNI2 fails to initialize, no sensor is attached, or the depth stream cannot open, `Init()` logs a single non-fatal warning, sets `isConnected()` to `false`, and returns `false` without throwing or blocking. `getLatestDepthFrame()` immediately returns `false`, and `Shutdown()` / `~XtionCamera()` only stop, join, close, and shut down resources that were actually started.

- **`DepthOverlayRenderer`** (`src/DepthOverlayRenderer.h`, `src/DepthOverlayRenderer.cpp`)
  - Uploads 16-bit millimeter depth frames to a `GL_R16UI` GPU texture (`GL_RED_INTEGER`, `GL_UNSIGNED_SHORT`).
  - **3D Point Cloud Mode** (`shader/depth_points_vert.glsl`, `shader/depth_points_frag.glsl`): Back-projects each pixel `(u, v, d)` in the vertex shader (`z = d * 0.001`, `x = (u - cx) * z / fx`, `y = (v - cy) * z / fy`, skipping `d == 0`), multiplies by `projection * view * modelTransform`, and colors points by depth + configurable tint.
  - **2D HUD Overlay Mode** (`shader/depth_hud_vert.glsl`, `shader/depth_hud_frag.glsl`): Renders a corner Picture-in-Picture (or optional full-screen) quad with `GL_DEPTH_TEST` disabled and premultiplied alpha blending enabled.
  - **Safe no-op:** Defaults to `DepthOverlayMode::Off` on startup. When no valid depth frame has been received yet, both 3D point cloud and 2D HUD rendering safely no-op with zero GL draw calls or texture sampling.

- **`PoseRenderer`** (`src/PoseRenderer.h`, `src/PoseRenderer.cpp`)
  - Renders 3D camera-space joint arrays (in millimeters) and bone index pairs right after `SplatRenderer` using the **exact same** `modelTransform` (`T_splat_from_cam`) shared with `DepthOverlayRenderer`.
  - Bones render as `GL_LINES` and joints render as pseudo-3D shaded spherical `GL_POINTS` (`shader/pose_vert.glsl`, `shader/pose_frag.glsl`).
  - Supports toggling `GL_DEPTH_TEST` (occluded by splats vs. always visible / X-ray).
  - Includes a hardcoded 15-joint NiTE2-compatible stick figure at `1.75 m` (`LoadTestSkeleton()`) for immediate alignment checks.
  - **Safe no-op:** Defaults to **off** on startup (`enabled = false`) for clean `.ply`-only viewing; toggleable via `v`. If the joint list is empty, rendering safely no-ops.

- **`XtionTransformConfig`** (`src/XtionTransformConfig.h`, `src/XtionTransformConfig.cpp`)
  - Shared calibration struct (`translation`, `rotationDeg` pitch/yaw/roll, `scale`) producing `T_splat_from_cam` (`ToMatrix()`) synchronized to both `DepthOverlayRenderer` and `PoseRenderer`, with JSON save/load persistence (`<scene>_xtion_calib.json`).

- **`DepthPoseDetector`** (`src/DepthPoseDetector.h`, `src/DepthPoseDetector.cpp`)
  - Built-in zero-dependency 3D pose estimator operating directly on `640×480` 16-bit depth frames from a horizontally mounted ASUS Xtion Pro or the `F4` mockup depth stream (~0.5 ms/frame), outputting 15 camera-space millimeter joints to `PoseRenderer`.

- **`AudioAnalyzer`** (`src/AudioAnalyzer.h`, `src/AudioAnalyzer.cpp`)
  - Native PulseAudio capture supporting multi-channel audio interfaces (auto-preferring Roland DUO-CAPTURE EX with Input 1 / Left channel isolation), Windows/WSLg `RDPSource`, Linux `.monitor` loopback, and a built-in `Demo Beat (120 BPM)` test generator, feeding GPU splat modulation (`3-View Beat Blend`, `3-View + Neon`, `Global Pulse`, `Per-Gaussian`).

---

## Linux / WSL2 Build

Install system dependencies (Ubuntu):

```bash
sudo apt update && sudo apt install -y \
  cmake \
  pkg-config \
  libopenni2-dev \
  libpulse-dev \
  libsdl2-dev \
  libglew-dev \
  libglm-dev \
  libpng-dev \
  libeigen3-dev \
  libopenxr-dev \
  nlohmann-json3-dev
```

Configure and build:

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

Run from inside `build/` (non-`SHIPPING` builds load `shader/`, `font/`, and `texture/` from `../`). On Windows 11 / WSL2, set `GALLIUM_DRIVER=d3d12` for hardware GPU acceleration:

```bash
cd build
GALLIUM_DRIVER=d3d12 ./splatapult ../data/test.ply
```

Or with your own `.ply` file:

```bash
cd build
GALLIUM_DRIVER=d3d12 ./splatapult /path/to/your_scene.ply
```

---

## Hotkeys

All keys avoid conflicts with existing Splatapult controls (`wasd`, arrow keys, `q/e`, `t/g`, `c`, `n/p`, `f`, `y/h`, `Return`, `F1`, `Esc`):

| Hotkey | Action |
|---|---|
| `o` | Cycle depth overlay mode: `Off` → `3D Point Cloud` → `2D HUD Overlay` → `Both` |
| `F3` | Directly toggle Xtion 3D depth point cloud visibility on/off (when camera/mockup is active) |
| `F4` | Toggle 30 FPS mockup depth stream (`640×480` animated room + humanoid matching the test skeleton) |
| `F5` / `F6` | Save / reload Xtion calibration to `<scene>_xtion_calib.json` (auto-loaded on startup) |
| `F7` | Toggle 2D depth HUD between Corner PiP and Translucent Full-Screen Alignment Overlay |
| `F8` | Toggle 3D Xtion camera frustum & origin axes gizmo |
| `F9` | Toggle built-in depth-based 3D pose detection on/off (horizontal Xtion camera or `F4` mockup stream) |
| `F10` | Toggle depth visuals off (pose-only mode: hides 2D depth image + 3D point cloud while keeping live pose detection running) |
| `v` | Toggle 3D pose skeleton visibility (`Off` by default on startup) |
| `z` | Toggle 3D pose skeleton `GL_DEPTH_TEST` (`Occluded` vs. `XRay` always visible) |
| `F2` | Toggle on-screen Xtion/Pose/Audio HUD readout + hotkey cheat sheet (`Off` by default on startup) |
| `j` / `l` | Translate `modelTransform` `-X` / `+X` (`±0.05 m`; hold `Shift` for `±0.01 m`) |
| `u` / `m` | Translate `modelTransform` `+Y` / `-Y` (`±0.05 m`; hold `Shift` for `±0.01 m`) |
| `i` / `k` | Translate `modelTransform` `-Z` / `+Z` (`±0.05 m`; hold `Shift` for `±0.01 m`) |
| `1` / `2` | Adjust `modelTransform` pitch `-` / `+` (`±5°`; hold `Shift` for `±1°`) |
| `3` / `4` | Adjust `modelTransform` yaw `-` / `+` (`±5°`; hold `Shift` for `±1°`) |
| `5` / `6` | Adjust `modelTransform` roll `-` / `+` (`±5°`; hold `Shift` for `±1°`) |
| `-` / `=` | Scale `modelTransform` down / up (`×0.95` / `×1.05`; hold `Shift` for `×0.99` / `×1.01`) |
| `b` | Align `modelTransform` to the current `FlyCam` pose |
| `0` | Reset `modelTransform` to default (`T=(0,0,0), R=(180,0,0), S=1.0`) |
| `x` | Print current `XtionTransformConfig` values and 4×4 `T_splat_from_cam` matrix to stdout |
| `r` | Cycle audio-reactive splat mode: `Off` → `3-View Beat Blend` → `3-View + Neon` → `Global Pulse` → `Per-Gaussian` (`Off` by default) |
| `[` / `]` | Decrease / increase audio modulation sensitivity `uAudioIntensity` (`±0.20`/`±0.25`; hold `Shift` for `±0.05`) |
| `\` | Cycle audio capture device (Roland DUO-CAPTURE / `RDP Source [Mic]` → `Demo Beat (120 BPM)` → `Monitor of RDP Sink [Loopback]`) |
| `'` | Cycle audio input channel: `In1(L)` (Input 1 / Left, default) → `In2(R)` → `Mix(L+R)` |
| `PageUp` / `PageDown` | Raise / lower raw RMS microphone noise threshold for 5s transient window & rhythm detection (`Shift` = fine step) |
| `7` / `8` / `9` | Camera tour: Record viewpoint (`7`), Undo / `Shift+8` Clear (`8`), Play/Pause rhythm-driven tour (`9`) |
| `,` / `.` / `;` | Camera tour: Base speed down/up (`,` / `.`), Save / `Shift+;` Reload `<scene>_tour.json` (`;`) |

---

## Plugging In Live 3D Pose Data (NiTE2 or External Pose Detector)

1. **Pose update method:** `PoseRenderer::SetSkeleton(const std::vector<glm::vec3>& jointsCamMm, const std::vector<PoseRenderer::Bone>& bones)` in `src/PoseRenderer.h`.
   - `jointsCamMm`: 3D joint positions in **camera-space millimeters** matching the depth back-projection axes (`+X` right, `+Y` down, `+Z` forward). If feeding raw NiTE2 world coordinates (`+Y` up), negate the `y` component so skeleton joints align with the back-projected depth cloud.
   - `bones`: pairs of joint indices `{a, b}`.
   - Calling `SetSkeleton(...)` replaces the hardcoded test skeleton and updates the HUD label from `Test` to `Live`.
2. **Per-frame hook:** In `App::Render()` (`src/app.cpp`) right before `poseRenderer->Render(cameraMat, projMat)` (or in `App::Process(dt)` if consuming from a background tracker thread).

---

## Summary of Files

- **Added:** `src/XtionCamera.h`, `src/XtionCamera.cpp`, `src/XtionTransformConfig.h`, `src/XtionTransformConfig.cpp`, `src/DepthOverlayRenderer.h`, `src/DepthOverlayRenderer.cpp`, `src/DepthPoseDetector.h`, `src/DepthPoseDetector.cpp`, `src/PoseRenderer.h`, `src/PoseRenderer.cpp`, `src/AudioAnalyzer.h`, `src/AudioAnalyzer.cpp`, `src/CameraTour.h`, `src/CameraTour.cpp`, `shader/depth_points_vert.glsl`, `shader/depth_points_frag.glsl`, `shader/depth_hud_vert.glsl`, `shader/depth_hud_frag.glsl`, `shader/pose_vert.glsl`, `shader/pose_frag.glsl`, `XTION_POSE_README.md`.
- **Modified:** `CMakeLists.txt`, `src/app.h`, `src/app.cpp`, `src/sdl_main.cpp`, `src/core/inputbuddy.cpp`, `src/splatrenderer.h`, `src/splatrenderer.cpp`, `shader/splat_vert.glsl`, `shader/splat_frag.glsl`, `README.md`.
