# Splatapult (Audio-Reactive + ASUS Xtion Pro Depth & 3D Pose Fork)

![Splatapult logo](/splatapult.png)

A real-time **3D Gaussian Splatting** viewer forked from [hyperlogic/splatapult](https://github.com/hyperlogic/splatapult), extended on **Linux / Windows 11 + WSL2** with:

- **Real-Time Audio-Reactive GPU Modulation** (`AudioAnalyzer` + vertex-shader covariance & 3D micro-displacement modulation — zero `.ply` CPU re-uploads):
  - **`3-View Beat Blend`** & **`3-View + Neon`** using a rolling **5-second adaptive audio window** that detects fitting transients, estimates tempo (~BPM), blends **Normal + Global Bloom + Per-Gaussian** simultaneously (with subtle purple/crimson-red/obsidian-black accents in `3-View + Neon`), and escalates intensity across beats while keeping the scene recognizable.
  - Standalone **`Global Pulse`** (bloomy scene-wide beat swell) and **`Per-Gaussian`** (deterministic per-splat bass/mid/high/transient dancing & breathing) modes, with smooth depth-mask-free feathered Gaussian blending.
  - Native PulseAudio capture supporting multi-channel USB audio interfaces (auto-preferring **Roland DUO-CAPTURE EX** on **Input 1 / Left**), Windows/WSLg mic/loopback, Linux `.monitor` loopback, and a built-in **`Demo Beat (120 BPM)`** test signal.
- **ASUS Xtion Pro (OpenNI2) Depth Overlay** (`XtionCamera` + `DepthOverlayRenderer`):
  - Background-threaded `640×480` 16-bit depth capture (`GL_R16UI` GPU texture).
  - Switchable **`3D Point Cloud`** (GPU back-projected into splat space), **`2D HUD Overlay`** (corner PiP), or **`Both`**.
- **3D Pose Skeleton Rendering & Live Calibration** (`PoseRenderer` + `XtionTransformConfig`):
  - Renders 3D camera-space joints (mm) as shaded spheres and bones as line segments sharing the exact `T_splat_from_cam` transform with the depth point cloud, with toggleable `GL_DEPTH_TEST` (occluded vs. X-ray).
  - Includes a toggleable 15-joint NiTE2-compatible test skeleton and live translation/rotation/scale calibration hotkeys.
- **Rhythm-Driven Camera Viewpoint Tour** (`CameraTour`):
  - Record custom viewpoints (`7`), preview the smooth 3D Catmull-Rom flight path, save/load `<scene>_tour.json` (`;`), and glide between viewpoints (`9`) with velocity surging on detected beats and floating in slow motion between kicks.
- **Safe `.ply`-Only Mode:** Launches cleanly with only a `.ply` file when no Xtion camera, pose stream, or audio server is available (all overlays and audio modulation default to **Off** on startup).

---

## Windows 11 + WSL2 Setup Guide

### 1. Prerequisites on Windows 11
1. **Install WSL2 with Ubuntu** (in Windows PowerShell as Administrator):
   ```powershell
   wsl --install -d Ubuntu
   ```
   Restart if prompted, then open Ubuntu and verify WSLg is active:
   ```bash
   echo "DISPLAY=$DISPLAY WAYLAND=$WAYLAND_DISPLAY PULSE=$PULSE_SERVER"
   ```
2. **Update your Windows GPU driver** (NVIDIA GeForce / AMD Adrenalin / Intel Arc/Iris) so WSL2's `/dev/dxg` Direct3D 12 bridge works for hardware OpenGL 4.6 acceleration.

---

### 2. Clone the Repository Inside WSL2
Clone inside the Linux filesystem (e.g., `~/dev/`) for fast compilation (avoid building inside `/mnt/c/...`):
```bash
mkdir -p ~/dev && cd ~/dev
git clone <YOUR_FORK_URL> splatapult
cd splatapult
```

---

### 3. Install Linux Build & Runtime Dependencies (Ubuntu / WSL2)
```bash
sudo apt update && sudo apt install -y \
  build-essential \
  cmake \
  pkg-config \
  libx11-dev \
  libgl1-mesa-dev \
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

---

### 4. Build Splatapult
```bash
cd ~/dev/splatapult
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

Verify OpenNI2 and PulseAudio linked cleanly:
```bash
ldd build/splatapult | grep -iE 'openni|pulse'
```

---

### 5. Run with Hardware GPU Acceleration on WSL2 / WSLg

> **Important (WSLg GPU Acceleration):** By default Mesa in WSL2 can fall back to CPU software rendering (`llvmpipe`). Prefixing with `GALLIUM_DRIVER=d3d12` routes OpenGL 4.6 directly to your Windows GPU via Direct3D 12.

Run from inside `build/` (non-`SHIPPING` builds resolve `shader/`, `font/`, and `texture/` relative to `../`):

```bash
cd ~/dev/splatapult/build
GALLIUM_DRIVER=d3d12 ./splatapult ../data/test.ply
```

To open a `.ply` stored on your Windows drive (for example, `Downloads`):
```bash
cd ~/dev/splatapult/build
GALLIUM_DRIVER=d3d12 ./splatapult /mnt/c/Users/<YourWindowsUsername>/Downloads/your_scene.ply
```

Optional: make WSLg GPU acceleration permanent in `~/.bashrc`:
```bash
echo 'export GALLIUM_DRIVER=d3d12' >> ~/.bashrc
source ~/.bashrc
```

#### Useful CLI Options
```text
splatapult [OPTIONS] FILE.ply

  -h, --help        Print usage and controls
  -d, --debug       Enable verbose debug logging (shows audio/camera init & mode switches)
  --nosh            Skip full spherical harmonics (higher FPS & lower VRAM on large .ply files / iGPUs)
  --max-splats=N    Prune loaded cloud to N highest-priority splats (great for Intel NUCs / iGPUs)
  --no-fps          Start with the FPS counter hidden (toggle anytime with F1)
  --audio-device=NAME  Prefer a specific PulseAudio capture device (e.g. DUO-CAPTURE)
  --audio-channel=CH   Audio input channel: 1 (Input 1/Left, default), 2 (Input 2/Right), or mix
  --noise-gate=VAL     Raw RMS mic noise threshold for 5s transient window (default 0.0003, 0 = off)
  --high-pass=HZ       Input high-pass filter cutoff in Hz to remove sub-bass rumble (default 45, 0 = off)
  -f, --fullscreen  Launch fullscreen
  --fp16 / --fp32   16-bit or 32-bit floating-point framebuffer
  -v, --openxr      Launch in VR mode using OpenXR runtime
```

---

### 6. Routing Windows 11 Audio into WSL2 (for Audio-Reactive Mode)

WSLg exposes two PulseAudio capture devices (`PULSE_SERVER=unix:/mnt/wslg/PulseServer`) plus a built-in synthetic beat generator:

| Source (cycle with `\`) | What It Captures |
|---|---|
| `RDP Source [Mic]` | Bridges your **Windows 11 default Recording device** into WSL2. |
| `Demo Beat (120 BPM)` | Built-in synthetic kick/snare/hi-hat generator for instant visual testing. |
| `Monitor of RDP Sink [Loopback]` | Captures audio played by **Linux apps running inside WSL2**. |

**To use Input 1 of a Roland DUO-CAPTURE EX (or any 2-channel USB audio interface):**
- **On Windows 11 + WSL2 (easiest):** In Windows Sound (`mmsys.cpl` → *Recording* tab), set **IN 1 (DUO-CAPTURE EX)** (or **IN 1-2 (DUO-CAPTURE EX)**) as the **Default Recording Device**. WSLg's `RDP Source` automatically bridges it into Splatapult.
- **On native Linux (e.g. Intel NUC) or WSL2 via `usbipd`:** Splatapult automatically detects and prefers a connected `DUO-CAPTURE` / `Roland` interface in native 2-channel stereo and **defaults to Input 1 (Left channel)** with zero bleed or attenuation from Input 2. You can also pass `--audio-device=DUO-CAPTURE --audio-channel=1` or press **`'`** live to cycle `In1(L)` / `In2(R)` / `Mix(L+R)`.

**To make Splatapult react to Windows desktop music (Spotify, Chrome, Ableton, etc.):**
1. Install a virtual audio loopback cable on Windows (e.g., **VB-Cable** or **VoiceMeeter**), or enable Windows **Stereo Mix** (`mmsys.cpl` → *Recording* tab).
2. Route your desktop playback to the virtual recording device and set it as the **Default Recording Device** in Windows Sound settings.
3. Launch Splatapult, press **`r`** once for **`3-View Beat Blend`**, and press **`F2`** to confirm live `Tr / L / M / H` levels and detected `~BPM`.

---

### 7. Optional: Connecting an ASUS Xtion Pro to WSL2

To pass a USB ASUS Xtion Pro from Windows 11 into WSL2:
1. Install [usbipd-win](https://github.com/dorssel/usbipd-win) in Windows PowerShell:
   ```powershell
   winget install --interactive --exact dorssel.usbipd-win
   ```
2. List and attach the Xtion Pro (PowerShell as Administrator):
   ```powershell
   usbipd list
   usbipd bind --busid <BUSID>
   usbipd attach --wsl --busid <BUSID>
   ```
3. Verify inside WSL2 (`lsusb` should show PrimeSense / ASUS Xtion).
4. Launch Splatapult and press **`o`** to cycle depth overlays (`Off` → `3D Point Cloud` → `2D HUD Overlay` → `Both`).

If no Xtion Pro is attached, Splatapult logs a single warning and runs cleanly in `.ply`-only mode — or press **`F4`** anytime to enable the built-in **30 FPS mockup depth stream** (`640×480` room + animated figure aligned with the test skeleton).

#### Calibrating & Aligning the Depth Image to a Gaussian Splat
1. Enable your live Xtion Pro (or press **`F4`** for the mockup depth stream) and press **`F2`** to show the calibration HUD + **`F8`** to show the 3D Xtion camera frustum.
2. Fly the viewer camera (`WASD` + mouse drag) to the physical camera's approximate position in the splat and press **`b`** to snap the Xtion transform to your current camera pose.
3. Press **`F7`** to toggle the **translucent full-screen 2D depth overlay** (or use `o` / `F3` for 3D point cloud) and refine alignment live:
   - Translation: `j/l` (X), `u/m` (Y), `i/k` (Z) — hold `Shift` for `1 cm` precision
   - Rotation: `1/2` (pitch), `3/4` (yaw), `5/6` (roll) — hold `Shift` for `1°` precision
   - Scale: `-` / `=` — hold `Shift` for `1%` steps
4. Press **`F5`** to save `<scene>_xtion_calib.json` alongside your `.ply` file (auto-loaded next time you open that scene; press **`F6`** to reload anytime).

---

### 8. Native Linux / Intel NUC Notes
- On native Linux (including Intel NUCs with Iris Xe / UHD integrated GPUs), **omit** `GALLIUM_DRIVER=d3d12` so Mesa uses the native Intel/AMD/NVIDIA driver directly.
- Verify hardware OpenGL 4.6 on the NUC with:
  ```bash
  lspci | grep -iE 'vga|3d|display'
  glxinfo -B | grep -iE 'vendor|device|opengl version'
  ```
- Use `--nosh` for better frame rates on integrated GPUs.
- Native Linux connects directly to USB sensors (no `usbipd-win`) and exposes native system audio `.monitor` devices directly via PulseAudio/PipeWire.

---

## Controls & Hotkeys

### Navigation & Scene
| Hotkey | Action |
|---|---|
| `W / A / S / D` | Move forward / left / back / right |
| `T / G` | Move up / down |
| `Q / E` | Roll camera |
| Left or Right Mouse Drag / Arrow Keys | Look around |
| `c` | Toggle between initial SfM point cloud (if `input.ply` present) and Gaussian splats |
| `n` / `p` | Jump to next / previous camera (if `cameras.json` present) |
| `f` / `y` / `h` | Toggle floor carpet / camera frustums / camera path |
| `F1` | Toggle FPS counter |
| `F2` | Toggle on-screen Xtion / Pose / Audio HUD readout + hotkey cheat sheet (off by default) |
| `Esc` | Quit |

### Audio-Reactive Splat Modulation
| Hotkey | Action |
|---|---|
| `r` | Cycle mode: `Off` → **`3-View Beat Blend`** → **`3-View + Neon`** (neon purple/magenta shift on per-Gaussian expansion) → `Global Pulse` → `Per-Gaussian` |
| `[` / `]` | Decrease / increase base modulation sensitivity (`±0.20` / `±0.25`; hold `Shift` for `±0.05`) |
| `\` | Cycle audio input: `RDP Source [Mic]` → `Demo Beat (120 BPM)` → `Monitor of RDP Sink [Loopback]` |
| `'` | Cycle audio input channel: `In1(L)` (Input 1 / Left, default) → `In2(R)` → `Mix(L+R)` |
| `PageUp` / `PageDown` | Raise / lower microphone noise threshold for 5s transient window & rhythm detection (`Shift` = fine step; live `Gate` vs `Raw` shown in `F2`) |

### Rhythm-Driven Camera Viewpoint Tour
| Hotkey | Action |
|---|---|
| `7` | Record current camera viewpoint (shows golden spline path preview while paused) |
| `8` / `Shift+8` | Undo last recorded viewpoint / Clear all viewpoints |
| `9` | Play / Pause rhythm-driven camera tour (mouse drag / arrow keys / `Q`/`E` look around freely and slowly return to the tour view when idle) |
| `,` / `.` | Decrease / Increase camera tour base speed |
| `;` / `Shift+;` | Save / Reload camera tour (`<scene>_tour.json`, auto-loaded on startup) |

### Xtion Pro Depth Overlay, 3D Pose & Live `T_splat_from_cam` Calibration
| Hotkey | Action |
|---|---|
| `o` | Cycle depth overlay: `Off` → `3D Point Cloud` → `2D HUD Overlay` → `Both` |
| `F3` | Directly toggle Xtion 3D depth point cloud visibility on/off (when camera/mockup is active) |
| `F4` | Toggle **30 FPS Mockup Xtion Depth Stream** (`640×480` animated room + figure matching the test skeleton) |
| `F5` / `F6` | **Save** / **Reload** Xtion-to-splat calibration (`<scene>_xtion_calib.json`, auto-loaded on startup) |
| `F7` | Toggle 2D depth HUD between **Corner PiP** and **Translucent Full-Screen Alignment Overlay** |
| `F8` | Toggle 3D **Xtion Camera Frustum & Origin Axes** visual calibration gizmo |
| `F9` | Toggle built-in **Depth-Based 3D Pose Detection** on/off (works out-of-the-box with a horizontally mounted Xtion Pro or `F4` mockup stream) |
| `F10` | Toggle **Depth Visuals Off / Pose-Only Mode** (hides both 2D depth image & 3D depth cloud and shows only the 3D pose while tracking continues) |
| `v` | Toggle 3D pose skeleton visibility (off by default; shows built-in 15-joint test skeleton until live joints are fed) |
| `z` | Toggle skeleton `GL_DEPTH_TEST` (`Occluded` vs. `XRay` always visible) |
| `j / l`, `u / m`, `i / k` | Calibrate `T_splat_from_cam` translation `X`, `Y`, `Z` (`±0.05 m`; hold `Shift` for `±0.01 m`) |
| `1 / 2`, `3 / 4`, `5 / 6` | Calibrate pitch, yaw, roll (`±5°`; hold `Shift` for `±1°`) |
| `-` / `=` | Scale down / up (`×0.95` / `×1.05`; hold `Shift` for `×0.99` / `×1.01`) |
| `b` | Align `T_splat_from_cam` to current camera pose |
| `0` | Reset `T_splat_from_cam` to default (`T=(0,0,0), R=(180,0,0), S=1.0`) |
| `x` | Print current `XtionTransformConfig` and 4×4 `T_splat_from_cam` matrix to console |

---

## Troubleshooting (Windows 11 / WSL2)

- **`Failed to load vertex shader shader/debugdraw_vert.glsl`:** Run `./splatapult` from inside the `build/` directory (`cd ~/dev/splatapult/build && ./splatapult ...`), or configure with `-DSHIPPING=ON` to copy `shader/`, `font/`, and `texture/` alongside the binary.
- **Very low FPS on WSL2:** Ensure `GALLIUM_DRIVER=d3d12` is set and add `--nosh` for large `.ply` files.
- **HUD shows `[Standby (press r)]`:** Audio capture initializes lazily when you first press `r` or `\` so `.ply`-only startup stays fast and lightweight.
- **`X connection to :0 broken` after sleep/monitor changes:** Wait ~2 seconds for WSLg to recover, or reset WSLg cleanly from Windows PowerShell with `wsl --shutdown`.

---

## Architecture & Extending Live 3D Pose

See [XTION_POSE_README.md](XTION_POSE_README.md) for detailed architecture notes and how to feed live 3D joint arrays from NiTE2 or an external pose detector into `PoseRenderer::SetSkeleton(...)`.

---

## Credits & License
Based on [Splatapult](https://github.com/hyperlogic/splatapult) by Anthony J. Thibault, licensed under the MIT License (see [LICENSE](LICENSE)).
