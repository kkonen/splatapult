/*%%HEADER%%*/

uniform usampler2D depthTex;
uniform vec2 depthRangeM; // (minDepthM, maxDepthM)
uniform float hudAlpha;
uniform int hasFrame;

in vec2 vUv;

out vec4 out_color;

vec3 DepthColorMap(float t)
{
    vec3 c0 = vec3(1.00, 0.90, 0.15);
    vec3 c1 = vec3(0.10, 0.95, 0.55);
    vec3 c2 = vec3(0.05, 0.65, 1.00);
    vec3 c3 = vec3(0.45, 0.15, 0.95);

    if (t < 0.3333)
    {
        return mix(c0, c1, t * 3.0);
    }
    else if (t < 0.6666)
    {
        return mix(c1, c2, (t - 0.3333) * 3.0);
    }
    else
    {
        return mix(c2, c3, (t - 0.6666) * 3.0);
    }
}

void main(void)
{
    // Subtle 1.5% border around the PiP quad
    bool isBorder = (vUv.x < 0.012 || vUv.x > 0.988 || vUv.y < 0.016 || vUv.y > 0.984);
    if (isBorder)
    {
        float a = clamp(hudAlpha, 0.0, 1.0);
        vec3 borderRgb = vec3(0.25, 0.85, 0.95);
        out_color = vec4(borderRgb * a, a);
        return;
    }

    if (hasFrame == 0)
    {
        // Translucent dark backdrop when no live depth frame has arrived yet
        float a = 0.45 * clamp(hudAlpha, 0.0, 1.0);
        out_color = vec4(vec3(0.06, 0.08, 0.12) * a, a);
        return;
    }

    ivec2 depthSize = textureSize(depthTex, 0);
    ivec2 coord = clamp(ivec2(vUv * vec2(depthSize)), ivec2(0), depthSize - ivec2(1));
    uint d = texelFetch(depthTex, coord, 0).r;

    if (d == 0u)
    {
        float a = 0.55 * clamp(hudAlpha, 0.0, 1.0);
        out_color = vec4(vec3(0.04, 0.05, 0.08) * a, a);
        return;
    }

    float z = float(d) * 0.001;
    float normDepth = clamp((z - depthRangeM.x) / max(depthRangeM.y - depthRangeM.x, 0.001), 0.0, 1.0);
    vec3 rgb = DepthColorMap(normDepth);
    float a = clamp(hudAlpha, 0.0, 1.0);

    // Pre-multiplied alpha output
    out_color = vec4(rgb * a, a);
}
