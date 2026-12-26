/*%%HEADER%%*/

uniform vec4 color;
uniform int renderMode;  // 0 = bone lines, 1 = shaded spherical joints

out vec4 out_color;

void main(void)
{
    vec3 rgb = color.rgb;
    float a = clamp(color.a, 0.0, 1.0);

    if (renderMode == 1)
    {
        vec2 p = gl_PointCoord * 2.0 - vec2(1.0);
        float r2 = dot(p, p);
        if (r2 > 1.0)
        {
            discard;
        }

        // Pseudo-3D sphere shading so joints stand out clearly against splats
        float nz = sqrt(max(0.0, 1.0 - r2));
        vec3 n = normalize(vec3(p.x, -p.y, nz));
        vec3 lightDir = normalize(vec3(0.45, 0.65, 0.85));
        float diff = max(dot(n, lightDir), 0.0);
        float spec = pow(max(dot(reflect(-lightDir, n), vec3(0.0, 0.0, 1.0)), 0.0), 18.0);
        rgb = rgb * (0.35 + 0.65 * diff) + vec3(0.35 * spec);

        // Soft anti-aliased edge
        float edge = 1.0 - smoothstep(0.86, 1.0, r2);
        a *= edge;
    }

    // Pre-multiplied alpha output matching splatapult's blend mode
    out_color = vec4(rgb * a, a);
}
