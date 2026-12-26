/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

//
// 3d gaussian splat vertex shader
//

/*%%HEADER%%*/

/*%%DEFINES%%*/

uniform mat4 viewMat;  // used to project position into view coordinates.
uniform mat4 projMat;  // used to project view coordinates into clip coordinates.
uniform vec4 projParams;  // x = HEIGHT / tan(FOVY / 2), y = Z_NEAR, z = Z_FAR
uniform vec4 viewport;  // x, y, WIDTH, HEIGHT
uniform vec3 eye;

// Real-time audio-reactive modulation uniforms (updated once per frame on CPU)
uniform float uAudioTransient;
uniform float uAudioLow;
uniform float uAudioMid;
uniform float uAudioHigh;
uniform float uAudioIntensity;
uniform float uAudioGlobalWeight;    // 0..1 blend weight for Global Pulse
uniform float uAudioPerGaussWeight;  // 0..1 blend weight for Per-Gaussian
uniform float uAudioComplementWeight;// 0..1 color-complement interpolation weight on Per-Gaussian scale-up
uniform int uAudioMode;              // 0 = Off, 1 = Active (weights control blend)

in vec4 position;  // center of the gaussian in object coordinates, (with alpha crammed in to w)

// spherical harmonics coeff for radiance of the splat
in vec4 r_sh0;  // sh coeff for red channel (up to third-order)
#ifdef FULL_SH
in vec4 r_sh1;
in vec4 r_sh2;
in vec4 r_sh3;
#endif
in vec4 g_sh0;  // sh coeff for green channel
#ifdef FULL_SH
in vec4 g_sh1;
in vec4 g_sh2;
in vec4 g_sh3;
#endif
in vec4 b_sh0;  // sh coeff for blue channel
#ifdef FULL_SH
in vec4 b_sh1;
in vec4 b_sh2;
in vec4 b_sh3;
#endif

// 3x3 covariance matrix of the splat in object coordinates.
in vec3 cov3_col0;
in vec3 cov3_col1;
in vec3 cov3_col2;

out vec4 geom_color;  // radiance of splat
out vec4 geom_cov2;  // 2D screen space covariance matrix of the gaussian
out vec2 geom_p;  // the 2D screen space center of the gaussian, (z is alpha)

vec3 ComputeRadianceFromSH(const vec3 v)
{
#ifdef FULL_SH
    float b[16];
#else
    float b[4];
#endif

    float vx2 = v.x * v.x;
    float vy2 = v.y * v.y;
    float vz2 = v.z * v.z;

    // zeroth order
    // (/ 1.0 (* 2.0 (sqrt pi)))
    b[0] = 0.28209479177387814f;

    // first order
    // (/ (sqrt 3.0) (* 2 (sqrt pi)))
    float k1 = 0.4886025119029199f;
    b[1] = -k1 * v.y;
    b[2] = k1 * v.z;
    b[3] = -k1 * v.x;

#ifdef FULL_SH
    // second order
    // (/ (sqrt 15.0) (* 2 (sqrt pi)))
    float k2 = 1.0925484305920792f;
    // (/ (sqrt 5.0) (* 4 (sqrt  pi)))
    float k3 = 0.31539156525252005f;
    // (/ (sqrt 15.0) (* 4 (sqrt pi)))
    float k4 = 0.5462742152960396f;
    b[4] = k2 * v.y * v.x;
    b[5] = -k2 * v.y * v.z;
    b[6] = k3 * (3.0f * vz2 - 1.0f);
    b[7] = -k2 * v.x * v.z;
    b[8] = k4 * (vx2 - vy2);

    // third order
    // (/ (* (sqrt 2) (sqrt 35)) (* 8 (sqrt pi)))
    float k5 = 0.5900435899266435f;
    // (/ (sqrt 105) (* 2 (sqrt pi)))
    float k6 = 2.8906114426405543f;
    // (/ (* (sqrt 2) (sqrt 21)) (* 8 (sqrt pi)))
    float k7 = 0.4570457994644658f;
    // (/ (sqrt 7) (* 4 (sqrt pi)))
    float k8 = 0.37317633259011546f;
    // (/ (sqrt 105) (* 4 (sqrt pi)))
    float k9 = 1.4453057213202771f;
    b[9] = -k5 * v.y * (3.0f * vx2 - vy2);
    b[10] = k6 * v.y * v.x * v.z;
    b[11] = -k7 * v.y * (5.0f * vz2 - 1.0f);
    b[12] = k8 * v.z * (5.0f * vz2 - 3.0f);
    b[13] = -k7 * v.x * (5.0f * vz2 - 1.0f);
    b[14] = k9 * v.z * (vx2 - vy2);
    b[15] = -k5 * v.x * (vx2 - 3.0f * vy2);

    float re = (b[0] * r_sh0.x + b[1] * r_sh0.y + b[2] * r_sh0.z + b[3] * r_sh0.w +
                b[4] * r_sh1.x + b[5] * r_sh1.y + b[6] * r_sh1.z + b[7] * r_sh1.w +
                b[8] * r_sh2.x + b[9] * r_sh2.y + b[10]* r_sh2.z + b[11]* r_sh2.w +
                b[12]* r_sh3.x + b[13]* r_sh3.y + b[14]* r_sh3.z + b[15]* r_sh3.w);

    float gr = (b[0] * g_sh0.x + b[1] * g_sh0.y + b[2] * g_sh0.z + b[3] * g_sh0.w +
                b[4] * g_sh1.x + b[5] * g_sh1.y + b[6] * g_sh1.z + b[7] * g_sh1.w +
                b[8] * g_sh2.x + b[9] * g_sh2.y + b[10]* g_sh2.z + b[11]* g_sh2.w +
                b[12]* g_sh3.x + b[13]* g_sh3.y + b[14]* g_sh3.z + b[15]* g_sh3.w);

    float bl = (b[0] * b_sh0.x + b[1] * b_sh0.y + b[2] * b_sh0.z + b[3] * b_sh0.w +
                b[4] * b_sh1.x + b[5] * b_sh1.y + b[6] * b_sh1.z + b[7] * b_sh1.w +
                b[8] * b_sh2.x + b[9] * b_sh2.y + b[10]* b_sh2.z + b[11]* b_sh2.w +
                b[12]* b_sh3.x + b[13]* b_sh3.y + b[14]* b_sh3.z + b[15]* b_sh3.w);
#else
    float re = (b[0] * r_sh0.x + b[1] * r_sh0.y + b[2] * r_sh0.z + b[3] * r_sh0.w);
    float gr = (b[0] * g_sh0.x + b[1] * g_sh0.y + b[2] * g_sh0.z + b[3] * g_sh0.w);
    float bl = (b[0] * b_sh0.x + b[1] * b_sh0.y + b[2] * b_sh0.z + b[3] * b_sh0.w);
#endif
    return vec3(0.5f, 0.5f, 0.5f) + vec3(re, gr, bl);
}

uint AudioHashU32(uint x)
{
    x ^= x >> 16u;
    x *= 0x7feb352du;
    x ^= x >> 15u;
    x *= 0x846ca68bu;
    x ^= x >> 16u;
    return x;
}

vec3 AudioHashVec3(uint id)
{
    uint h0 = AudioHashU32(id ^ 0x9e3779b9u);
    uint h1 = AudioHashU32(h0 ^ 0x85ebca6bu);
    uint h2 = AudioHashU32(h1 ^ 0xc2b2ae35u);
    return vec3(
        float(h0 & 0x00ffffffu) / 16777215.0f,
        float(h1 & 0x00ffffffu) / 16777215.0f,
        float(h2 & 0x00ffffffu) / 16777215.0f
    );
}

void ComputeAudioModulation(vec3 splatPos, out float scaleMul, out vec3 posOffset, out float colorBoost, out float complementMix)
{
    scaleMul = 1.0f;
    posOffset = vec3(0.0f);
    colorBoost = 1.0f;
    complementMix = 0.0f;

    float gW = clamp(uAudioGlobalWeight, 0.0f, 1.0f);
    float pW = clamp(uAudioPerGaussWeight, 0.0f, 1.0f);
    if (uAudioMode == 0 || (gW + pW) <= 0.0001f)
    {
        return;
    }

    // 1. Global bloom pulse contribution
    float globalScale = 1.0f;
    float globalColorBoost = 1.0f;
    if (gW > 0.0001f)
    {
        float energy = 0.65f * uAudioTransient + 0.35f * uAudioLow + 0.20f * uAudioMid + 0.15f * uAudioHigh;
        globalScale = clamp(1.0f + energy * uAudioIntensity * 1.45f, 0.15f, 3.0f);
        globalColorBoost = 1.0f + clamp(uAudioTransient * uAudioIntensity * 0.25f, 0.0f, 0.65f);
    }

    // 2. Per-Gaussian varied contribution
    float perGaussScale = 1.0f;
    vec3 perGaussOffset = vec3(0.0f);
    float perGaussColorBoost = 1.0f;
    if (pW > 0.0001f)
    {
        // Deterministic per-Gaussian hash using gl_VertexID (stable across radix sort order)
        vec3 rnd = AudioHashVec3(uint(gl_VertexID));

        float bandSignal;
        if (rnd.x < 0.34f)
        {
            bandSignal = uAudioLow * 1.15f + uAudioTransient * 0.80f;
        }
        else if (rnd.x < 0.67f)
        {
            bandSignal = uAudioMid * 1.15f + uAudioTransient * 0.65f;
        }
        else
        {
            bandSignal = uAudioHigh * 1.20f + uAudioTransient * 1.10f;
        }

        // Half of Gaussians bloom strongly while the other half contract/sharpen on hits
        float polarity = (rnd.y < 0.48f) ? -0.85f : 1.75f;
        float sensitivity = mix(0.55f, 1.75f, rnd.z);
        float spatialRipple = 0.70f + 0.30f * sin(dot(splatPos, vec3(2.4f, 3.5f, 1.9f)) + rnd.y * 6.2831853f);
        perGaussScale = clamp(1.0f + polarity * sensitivity * spatialRipple * bandSignal * uAudioIntensity, 0.15f, 3.0f);

        // Subtle deterministic 3D micro-displacement on transient hits so the cloud breathes in 3D
        vec3 dir = normalize(rnd * 2.0f - vec3(1.0f) + vec3(0.001f));
        float jitterAmp = clamp(uAudioTransient * uAudioIntensity * 0.06f * sensitivity, 0.0f, 0.30f);
        perGaussOffset = dir * jitterAmp;

        // Crisp radiance highlight on beats for expanding Gaussians
        float hitGlow = (polarity > 0.0f) ? (uAudioTransient * uAudioIntensity * 0.35f * rnd.z) : 0.0f;
        perGaussColorBoost = 1.0f + clamp(hitGlow, 0.0f, 0.90f);
    }

    // Smooth simultaneous 3-view blend: Normal (1.0) + Global Bloom + Per-Gaussian Motion.
    // Normal remains anchored by (1 - blendTotal), while Global and Per-Gaussian layer cleanly.
    float blendTotal = clamp(gW + pW, 0.0f, 1.0f);
    float normalW = 1.0f - blendTotal;
    float effectSum = max(gW + pW, 0.0001f);
    float gNorm = gW / effectSum;
    float pNorm = pW / effectSum;

    // Layer Global bloom and Per-Gaussian motion together so both shine simultaneously
    float combinedEffectScale = mix(globalScale, perGaussScale, pNorm) * mix(1.0f, globalScale, gNorm * 0.35f);
    scaleMul = clamp(normalW * 1.0f + blendTotal * combinedEffectScale, 0.15f, 3.0f);
    posOffset = pW * perGaussOffset;
    colorBoost = normalW * 1.0f + gW * globalColorBoost + pW * perGaussColorBoost;

    // Subtle, moody color shift on expanding Gaussians (kept restrained so real colors breathe through)
    float scaleIncrease = smoothstep(0.10f, 0.90f, (perGaussScale - 1.0f) / 1.05f);
    float beatDrive = clamp(pW * 1.45f, 0.0f, 1.0f);
    complementMix = clamp(scaleIncrease * beatDrive * clamp(uAudioComplementWeight, 0.0f, 1.0f), 0.0f, 0.65f);
}

vec3 ComputeNeonTriToneShift(vec3 rgb, float mixStrength)
{
    vec3 c = clamp(rgb, 0.0f, 1.0f);
    float lum = dot(c, vec3(0.299f, 0.587f, 0.114f));
    float tone = clamp(0.25f + lum * 0.75f, 0.0f, 1.0f);

    // Deterministic per-Gaussian palette selection: purple, crimson red, and deep obsidian black
    vec3 h = AudioHashVec3(uint(gl_VertexID) ^ 0x517cc1b7u);
    vec3 targetColor;
    float localStrength = mixStrength;

    if (h.x < 0.36f)
    {
        // Restrained deep violet / soft neon purple
        vec3 darkViolet = vec3(0.16f, 0.03f, 0.30f);
        vec3 softPurple = vec3(0.50f, 0.10f, 0.76f);
        targetColor = mix(darkViolet, softPurple, tone);
        localStrength *= 0.80f;
    }
    else if (h.x < 0.72f)
    {
        // Moody crimson / neon red
        vec3 darkCrimson = vec3(0.30f, 0.02f, 0.05f);
        vec3 neonRed     = vec3(0.88f, 0.08f, 0.14f);
        targetColor = mix(darkCrimson, neonRed, tone);
        localStrength *= 0.88f;
    }
    else
    {
        // Deep ink black / obsidian void accents for dramatic dark contrast
        targetColor = vec3(0.015f, 0.010f, 0.020f);
        localStrength = clamp(mixStrength * 1.25f, 0.0f, 0.85f);
    }

    return mix(rgb, targetColor, clamp(localStrength, 0.0f, 1.0f));
}

#ifdef FRAMEBUFFER_SRGB
float SRGBToLinearF(float srgb)
{
    if (srgb <= 0.04045f)
    {
        return srgb / 12.92f;
    }
    else
    {
        return pow((srgb + 0.055f) / 1.055f, 2.4f);
    }
}

vec3 SRGBToLinear(const vec3 srgbColor)
{
    vec3 linearColor;
    for (int i = 0; i < 3; ++i) // Convert RGB, leave A unchanged
    {
        linearColor[i] = SRGBToLinearF(srgbColor[i]);
    }
    return linearColor;
}
#endif

void main(void)
{
    // t is in view coordinates
    float alpha = position.w;
    if (alpha <= (1.0f / 255.0f))
    {
        gl_Position = vec4(0.0f, 0.0f, -10.0f, 1.0f);
        geom_color = vec4(0.0f);
        geom_cov2 = vec4(1.0f, 0.0f, 0.0f, 1.0f);
        geom_p = vec2(0.0f);
        return;
    }
    float audioScale;
    vec3 audioPosOffset;
    float audioColorBoost;
    float audioComplementMix;
    ComputeAudioModulation(position.xyz, audioScale, audioPosOffset, audioColorBoost, audioComplementMix);
    vec3 modulatedPos = position.xyz + audioPosOffset;
    vec4 t = viewMat * vec4(modulatedPos, 1.0f);
    if (t.z >= -projParams.y)
    {
        gl_Position = vec4(0.0f, 0.0f, -10.0f, 1.0f);
        geom_color = vec4(0.0f);
        geom_cov2 = vec4(1.0f, 0.0f, 0.0f, 1.0f);
        geom_p = vec2(0.0f);
        return;
    }

    //float X0 = viewport.x;
    float X0 = viewport.x * (0.00001f * projParams.y);  // one weird hack to prevent projParams from being compiled away
    float Y0 = viewport.y;
    float WIDTH = viewport.z;
    float HEIGHT = viewport.w;
    float Z_NEAR = projParams.y;
    float Z_FAR = projParams.z;

    // J is the jacobian of the projection and viewport transformations.
    // this is an affine approximation of the real projection.
    // because gaussians are closed under affine transforms.
    float SX = projMat[0][0];
    float SY = projMat[1][1];
    float WZ =  projMat[3][2];
    float tzSq = t.z * t.z;
    float jsx = -(SX * WIDTH) / (2.0f * t.z);
    float jsy = -(SY * HEIGHT) / (2.0f * t.z);
    float jtx = (SX * t.x * WIDTH) / (2.0f * tzSq);
    float jty = (SY * t.y * HEIGHT) / (2.0f * tzSq);
    float jtz = ((Z_FAR - Z_NEAR) * WZ) / (2.0f * tzSq);
    mat3 J = mat3(vec3(jsx, 0.0f, 0.0f),
                  vec3(0.0f, jsy, 0.0f),
                  vec3(jtx, jty, jtz));

    // combine the affine transforms of W (viewMat) and J (approx of viewportMat * projMat)
    // using the fact that the new transformed covariance matrix V_Prime = JW * V * (JW)^T
    mat3 W = mat3(viewMat);
    mat3 V = mat3(cov3_col0, cov3_col1, cov3_col2);
    mat3 JW = J * W;
    mat3 V_prime = JW * V * transpose(JW);

    // now we can 'project' the 3D covariance matrix onto the xy plane by just dropping the last column and row.
    mat2 cov2D = mat2(V_prime) * (audioScale * audioScale);

    // use the fact that the convolution of a gaussian with another gaussian is the sum
    // of their covariance matrices to apply a low-pass filter to anti-alias the splats
    cov2D[0][0] += 0.3f;
    cov2D[1][1] += 0.3f;
    geom_cov2 = vec4(cov2D[0], cov2D[1]); // cram it into a vec4

    // geom_p is the gaussian center transformed into screen space
    vec4 p4 = projMat * t;
    geom_p = vec2(p4.x / p4.w, p4.y / p4.w);
    geom_p.x = 0.5f * (WIDTH + (geom_p.x * WIDTH) + (2.0f * X0));
    geom_p.y = 0.5f * (HEIGHT + (geom_p.y * HEIGHT) + (2.0f * Y0));

    // Soften opacity slightly as Gaussians expand during audio modulation so large splats
    // blend smoothly instead of looking like thick overlapping discs.
    if (audioScale > 1.0f)
    {
        float activeBlend = clamp(uAudioGlobalWeight + uAudioPerGaussWeight, 0.0f, 1.0f);
        alpha *= mix(1.0f, 1.0f / pow(audioScale, 0.55f), activeBlend);
    }

    // compute radiance from sh
    vec3 v = normalize(modulatedPos - eye);
    vec3 baseRadiance = ComputeRadianceFromSH(v);
    float finalColorBoost = audioColorBoost;
    if (audioComplementMix > 0.0001f)
    {
        baseRadiance = ComputeNeonTriToneShift(baseRadiance, audioComplementMix);
        // Keep dark black accents deep and red/purple rich without washing out
        finalColorBoost = mix(audioColorBoost, 1.0f, clamp(audioComplementMix * 1.4f, 0.0f, 1.0f));
    }
    geom_color = vec4(baseRadiance * finalColorBoost, alpha);

#ifdef FRAMEBUFFER_SRGB
    // The SIBR reference renderer uses sRGB throughout,
    // i.e. the splat colors are sRGB, the gaussian and alpha-blending occurs in sRGB space.
    // However, in vr our shader output must be in linear space,
    // in order for openxr color conversion to work.
    // So, we convert the splat color to linear,
    // but the guassian and alpha-blending occur in linear space.
    // This leads to results that don't quite match the SIBR reference.
    geom_color.rgb = SRGBToLinear(geom_color.rgb);
#endif

    // gl_Position is in clip coordinates.
    gl_Position = p4;
}
