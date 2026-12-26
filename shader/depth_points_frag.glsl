/*%%HEADER%%*/

uniform vec4 pointTint;   // rgb = tint color, a = blend weight [0..1]
uniform float pointAlpha;

in float vNormDepth;
in float vValid;

out vec4 out_color;

vec3 DepthColorMap(float t)
{
    // Vivid near-to-far ramp (warm yellow/orange near -> cyan -> deep blue far)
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
    if (vValid < 0.5)
    {
        discard;
    }

    vec2 centered = gl_PointCoord - vec2(0.5);
    if (dot(centered, centered) > 0.25)
    {
        discard;
    }

    vec3 baseColor = DepthColorMap(vNormDepth);
    vec3 rgb = mix(baseColor, pointTint.rgb, clamp(pointTint.a, 0.0, 1.0));
    float a = clamp(pointAlpha, 0.0, 1.0);

    // Pre-multiplied alpha output matching splatapult's blend state
    out_color = vec4(rgb * a, a);
}
